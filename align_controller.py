# -*- coding: utf-8 -*-
"""
小范围自动对准式无线充电器 —— 核心螺旋寻优与状态机引擎

完整业务流程（严格贴合实验参数与边界安全）：
1. 初始位置由用户手动设为 (0, 0)，开始时锁定 G92 X0 Y0 + G90。
2. 全局螺旋搜索 (COARSE_SPIRAL)：
   - 以指定速度（默认 F100）沿阿基米德螺旋线在 X[-30,30], Y[-30,30] 范围内扫描；
   - 严禁超过安全移动范围；
   - 边走边高频读取实时电功率：
     * 一旦功率 > 8W -> 立即停止，进入 CHARGING！
     * 一旦功率 > 1W -> 立即发送 ! 刹停，进入 WAIT_RAMP！
3. 原地等待功率爬升 (WAIT_RAMP)：
   - 充分考虑“即使对准，功率爬升到 8W 也需要约 20s 渐变过程”；
   - 原地静止等待（默认 25s，可界面调参；若临近超时时仍在显著上升自动宽限）；
   - 若期间功率达到 > 8W -> 进入 CHARGING（对准成功）！
   - 若等待超时仍无法超过 8W -> 进入 FINE_SPIRAL！
4. 触发点附近局部精细螺旋搜寻 (FINE_SPIRAL)：
   - 以发现 >1W 的点（或迄今功率最高点）为中心，生成精细小螺旋（严格裁剪在 [-30,30] 内）；
   - 逐点移动并短停观测：若某点功率 > 8W 直接成功；若某点功率显著上升或 > 1W 且优于此前，原地耐心等待最多 25s 看能否冲破 8W；若掉回 < 1W 则快速跳往下一个螺旋点；
   - 直至找到电功率 > 8W 的位置！
5. 稳定充电监测 (CHARGING)：
   - 锁定静止位置并持续监控充电功率，支持导出完整 CSV 实验记录。
"""

from __future__ import annotations

import collections
import csv
import io
import math
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

from power_client import PowerMonitor, get_default_power_url
from serial_grbl import GrblClient, MockGrblClient


# ============================================================
# 1. 平面螺旋路径生成器（带严格矩形安全边界裁剪）
# ============================================================

def generate_archimedean_spiral(
    cx: float,
    cy: float,
    max_radius: float,
    ring_spacing: float,
    segment_len: float,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    include_center: bool = True,
) -> List[Tuple[float, float]]:
    """
    生成以 (cx, cy) 为中心、严格限定在 [x_min, x_max] x [y_min, y_max] 内的阿基米德螺旋航点序列。
    - ring_spacing: 相邻两圈径向间距 (mm)，例如大搜索 10mm，局部细搜 4mm
    - segment_len: 相邻两航点之间的弧长步距 (mm)，小步距保证曲线圆滑且可毫秒级中断
    """
    pts: List[Tuple[float, float]] = []
    if include_center and (x_min <= cx <= x_max and y_min <= cy <= y_max):
        pts.append((round(cx, 2), round(cy, 2)))

    b = max(ring_spacing, 1.0) / (2.0 * math.pi)
    theta = 0.0
    # 覆盖正方形四个角落需要最大半径达到对角线长度
    r_limit = max_radius

    while True:
        r = b * theta
        if r > r_limit:
            break
        px = cx + r * math.cos(theta)
        py = cy + r * math.sin(theta)

        if x_min <= px <= x_max and y_min <= py <= y_max:
            rx, ry = round(px, 2), round(py, 2)
            if not pts or math.hypot(rx - pts[-1][0], ry - pts[-1][1]) >= max(0.8, segment_len * 0.5):
                pts.append((rx, ry))

        # 根据当前半径自适应增加角度，使弧长近似等于 segment_len
        d_theta = segment_len / max(r, ring_spacing * 0.35)
        d_theta = min(d_theta, math.pi / 4.0)
        theta += d_theta

        if len(pts) > 2500 or theta > 200.0 * math.pi:
            break

    return pts


def generate_serpentine_rows(
    x_lo: float,
    x_hi: float,
    y_lo: float,
    y_hi: float,
    step: float,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    anchor_x: float,
    anchor_y: float,
    outward_dx: float = 1.0,
    outward_dy: float = 0.0,
    half_shift: bool = False,
) -> List[List[Tuple[float, float]]]:
    """
    生成整齐有序、零交叉、零重复的“双翼弓字形（蛇形）”扫描行序列！
    - 锚定在 (anchor_x, anchor_y)，保证第 1 趟 (half_shift=False) 与第 2 趟半步错位加密 (half_shift=True)
      在数学上 100% 零重合，合并后等价于 step/2 超密覆盖；
    - 第 1 翼从命中点所在行出发，先朝远离原点 (0,0) 的外扩方向逐行弓字形清扫（因为大螺旋总先碰内缘！），
      且首行直接从命中点朝外扩方向直插手机核心，不走回头路；
    - 第 2 翼再以同样的弓字形平滑补扫另一侧剩余行，所有坐标严格裁剪在 [x_min, x_max] x [y_min, y_max] 内。
    """
    step = max(1.0, float(step))
    bx0 = max(float(x_min), min(float(x_max), float(x_lo)))
    bx1 = max(float(x_min), min(float(x_max), float(x_hi)))
    by0 = max(float(y_min), min(float(y_max), float(y_lo)))
    by1 = max(float(y_min), min(float(y_max), float(y_hi)))
    if bx0 > bx1:
        bx0, bx1 = bx1, bx0
    if by0 > by1:
        by0, by1 = by1, by0

    shift = 0.5 * step if half_shift else 0.0

    def _axis_vals(lo: float, hi: float, anc: float) -> List[float]:
        k0 = int(math.floor((lo - anc - shift) / step)) - 1
        k1 = int(math.ceil((hi - anc - shift) / step)) + 1
        vals: List[float] = []
        for k in range(k0, k1 + 1):
            v = round(anc + shift + k * step, 2)
            if lo - 1e-4 <= v <= hi + 1e-4:
                v_clamped = round(max(lo, min(hi, v)), 2)
                if not vals or abs(v_clamped - vals[-1]) >= step * 0.4:
                    vals.append(v_clamped)
        if not vals:
            vals.append(round((lo + hi) * 0.5, 2))
        return vals

    xs = _axis_vals(bx0, bx1, anchor_x)
    ys = _axis_vals(by0, by1, anchor_y)

    # 根据外扩主方向自动选择水平弓字形（主外扩在 X）或垂直弓字形（主外扩在 Y）
    horizontal = abs(outward_dx) >= abs(outward_dy)
    rows: List[List[Tuple[float, float]]] = []

    if horizontal:
        # 找到最靠近 anchor_y 的起始行索引
        start_y_idx = min(range(len(ys)), key=lambda i: abs(ys[i] - anchor_y))
        if outward_dy < -0.05:
            wing1_ys = list(reversed(ys[: start_y_idx + 1]))  # 从 anchor_y 向下（外扩）
            wing2_ys = ys[start_y_idx + 1 :]                  # 再补扫上方剩余行
        else:
            wing1_ys = ys[start_y_idx:]                       # 从 anchor_y 向上（外扩）
            wing2_ys = list(reversed(ys[:start_y_idx]))       # 再补扫下方剩余行

        # 首行优先朝 outward_dx 方向推进
        going_neg_x = outward_dx < 0.0
        for wing_idx, wing_ys in enumerate((wing1_ys, wing2_ys)):
            if not wing_ys:
                continue
            cur_neg_x = going_neg_x if wing_idx == 0 else (not going_neg_x)
            for row_i, yv in enumerate(wing_ys):
                row_xs = list(reversed(xs)) if cur_neg_x else list(xs)
                # 首翼第 0 行：若 anchor_x 在行中间，先从靠近 anchor_x 的点直插外扩端，再在后续行回扫，避免首步倒退！
                if wing_idx == 0 and row_i == 0 and not half_shift:
                    if cur_neg_x:
                        front = [xv for xv in row_xs if xv <= anchor_x + step * 0.6]
                        if len(front) >= 2:
                            row_xs = front
                    else:
                        front = [xv for xv in row_xs if xv >= anchor_x - step * 0.6]
                        if len(front) >= 2:
                            row_xs = front
                rows.append([(xv, yv) for xv in row_xs])
                cur_neg_x = not cur_neg_x
    else:
        start_x_idx = min(range(len(xs)), key=lambda i: abs(xs[i] - anchor_x))
        if outward_dx < -0.05:
            wing1_xs = list(reversed(xs[: start_x_idx + 1]))
            wing2_xs = xs[start_x_idx + 1 :]
        else:
            wing1_xs = xs[start_x_idx:]
            wing2_xs = list(reversed(xs[:start_x_idx]))

        going_neg_y = outward_dy < 0.0
        for wing_idx, wing_xs in enumerate((wing1_xs, wing2_xs)):
            if not wing_xs:
                continue
            cur_neg_y = going_neg_y if wing_idx == 0 else (not going_neg_y)
            for col_i, xv in enumerate(wing_xs):
                col_ys = list(reversed(ys)) if cur_neg_y else list(ys)
                if wing_idx == 0 and col_i == 0 and not half_shift:
                    if cur_neg_y:
                        front = [yv for yv in col_ys if yv <= anchor_y + step * 0.6]
                        if len(front) >= 2:
                            col_ys = front
                    else:
                        front = [yv for yv in col_ys if yv >= anchor_y - step * 0.6]
                        if len(front) >= 2:
                            col_ys = front
                rows.append([(xv, yv) for yv in col_ys])
                cur_neg_y = not cur_neg_y

    return rows


def generate_local_grid_spiral(
    cx: float,
    cy: float,
    max_radius: float,
    step: float,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
) -> List[Tuple[float, float]]:
    """
    生成局部精细搜索的方形螺旋驻点序列（从内向外绕圈：右->上->左->下），
    特别适合在 >1W 点附近逐圈精细试探（每点间隔 step mm）。
    """
    pts: List[Tuple[float, float]] = []
    gx, gy = 0, 0
    dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    dir_idx = 0
    leg_len = 1
    max_rings = int(math.ceil(max_radius / max(step, 1.0))) + 1

    while max(abs(gx), abs(gy)) <= max_rings:
        for _ in range(2):
            dx, dy = dirs[dir_idx % 4]
            dir_idx += 1
            for _ in range(leg_len):
                gx += dx
                gy += dy
                px = round(cx + gx * step, 2)
                py = round(cy + gy * step, 2)
                if math.hypot(px - cx, py - cy) > max_radius + step * 0.5:
                    continue
                if x_min <= px <= x_max and y_min <= py <= y_max:
                    pts.append((px, py))
        leg_len += 1
        if len(pts) > 400:
            break
    return pts


# ============================================================
# 2. 自动对准系统总控中心（整合机械 + 电磁 + 状态机 + 日志）
# ============================================================

class AlignmentSystem:
    """整合 GRBL 平台控制、实时功率读取与自动螺旋对准状态机。"""

    def __init__(self):
        self._lock = threading.Lock()
        self.logs: Deque[Dict[str, str]] = collections.deque(maxlen=300)

        # 默认核心参数（完全按照多次实测 CSV 与手动充电高原曲线设定，可在界面实时调节）
        self.config: Dict[str, Any] = {
            "port": "COM3",
            "baudrate": 115200,
            "power_url": get_default_power_url(),
            "feed_rate": 100.0,         # 移动速度 F100
            "x_min": -30.0,             # X 最小安全范围
            "x_max": 30.0,              # X 最大安全范围
            "y_min": -30.0,             # Y 最小安全范围
            "y_max": 30.0,              # Y 最大安全范围
            "p_detect": 2.0,            # > 2.0W 再切入局部精搜（避免在距正中心 16mm 的外缘过早停下；若全程未达 2W 自动回退 >1W 弱点）
            "p_charge": 6.0,            # 稳定 >= 6W 认为开始正常充电（兼容 6.7W 与 9.4W 实测稳态）
            "p_nonzero": 0.35,          # 高原判定底线（高于 0.26W 空载 Ping，精准捕捉 0.55W 起步高原）
            "p_extend_peak": 3.0,       # 强耦合峰值参考阈值
            "wait_ramp_sec": 40.0,      # 捕获高原后原地等待爬升至稳定充电的时长（超时仍在爬升自动 +12s）
            "coarse_spacing": 10.0,     # 全局螺旋圈距 (mm)
            "coarse_seg_len": 2.5,      # 全局螺旋分段步长 (mm)
            "fine_radius": 15.0,        # 局部蛇形扫描半宽 (mm -> 覆盖 30mm x 30mm 大区域，绝不被假高峰困在小框里！)
            "fine_step": 3.5,           # 局部蛇形行距与步距 (mm；第 2 趟自动半步 1.75mm 错位加密，零重复点！)
            "outward_shift": 4.0,       # 蛇形区域沿远离原点方向的外扩偏置 (mm，补偿大螺旋总先碰内缘的几何规律)
            "micro_radius": 6.0,        # 兼容旧配置字段
            "micro_step": 1.75,         # 第 2 趟半步加密等效步距参考值
            "fine_probe_sec": 7.0,      # 单点最大常规观测时长 (s；冷区 3.0s 速退，>=1.5W 单峰回落 1.8s 速退)
            "zero_on_start": True,      # 开始搜索前自动将当前位置设为 (0,0)
            "sim_mode": False,          # 仿真模式开关
            "sim_phone_x": 14.0,        # 仿真手机中心 X
            "sim_phone_y": -10.0,       # 仿真手机中心 Y
            "sim_speed_x": 1.0,         # 仿真倍速（1.0=真实速度，可调快加速彩排）
        }

        self.grbl: Any = GrblClient(log_cb=self.add_log)
        self.power = PowerMonitor(
            base_url=self.config["power_url"],
            poll_interval=0.45,
            log_cb=self.add_log,
        )
        self.power.start()

        # 状态机与可视化状态
        self.state: str = "IDLE"  # IDLE / COARSE_SPIRAL / WAIT_RAMP / FINE_SPIRAL / CHARGING / STOPPED / FAILED
        self.state_detail: str = "系统就绪：请先连接串口，手动将线圈置中 (0,0)，点击“开始自动对准”"
        self.running: bool = False
        self._abort_evt = threading.Event()
        self._worker_thread: Optional[threading.Thread] = None

        self.start_time: Optional[float] = None
        self.elapsed_sec: float = 0.0
        self.wait_remaining_sec: float = 0.0
        self.wait_total_sec: float = 0.0

        # 可视化轨迹与热点记录
        self.planned_coarse_path: List[Tuple[float, float]] = []
        self.planned_fine_path: List[Tuple[float, float]] = []
        self.visited_trail: Deque[Dict[str, float]] = collections.deque(maxlen=1500)
        self.hit_point: Optional[Tuple[float, float]] = None
        self.best_point: Optional[Tuple[float, float, float]] = None  # (x, y, power) 仅由静止准确测量更新
        self.final_charge_point: Optional[Tuple[float, float, float]] = None
        self.stationary_records: List[Dict[str, Any]] = []          # 记录每个静止精搜点的真实 (x, y, peak_p, zone, nz_dur)
        self._cold_points: List[Tuple[float, float]] = []            # 已确认的外围冷区点（供 Qi 静默锁定快速复位）
        self._lockout_reset_count: int = 0
        self._last_lockout_reset_t: float = 0.0
        self._consec_high_fails: int = 0                             # 连续偏心高功率单峰失败计数

        # CSV 实验数据记录
        self.experiment_rows: List[Dict[str, Any]] = []

        self._rebuild_coarse_preview()
        self.add_log("info", "自动对准式无线充电控制系统已启动，正在监听实时功率数据源...")

        # 启动轨迹与位置定时采集线程（保证手动移动和充电时界面也能实时刷新轨迹与坐标）
        self._bg_stop = threading.Event()
        self._bg_thread = threading.Thread(target=self._telemetry_loop, daemon=True)
        self._bg_thread.start()

    def shutdown(self) -> None:
        self.emergency_stop()
        self._bg_stop.set()
        self.power.stop()
        try:
            self.grbl.disconnect()
        except Exception:
            pass

    def add_log(self, level: str, msg: str) -> None:
        ts = time.strftime("%H:%M:%S")
        with self._lock:
            self.logs.append({"ts": ts, "level": level, "msg": msg})

    def _rebuild_coarse_preview(self) -> None:
        cfg = self.config
        max_r = math.hypot(
            max(abs(cfg["x_min"]), abs(cfg["x_max"])),
            max(abs(cfg["y_min"]), abs(cfg["y_max"])),
        )
        self.planned_coarse_path = generate_archimedean_spiral(
            cx=0.0,
            cy=0.0,
            max_radius=max_r,
            ring_spacing=float(cfg["coarse_spacing"]),
            segment_len=float(cfg["coarse_seg_len"]),
            x_min=float(cfg["x_min"]),
            x_max=float(cfg["x_max"]),
            y_min=float(cfg["y_min"]),
            y_max=float(cfg["y_max"]),
            include_center=True,
        )

    def _telemetry_loop(self) -> None:
        """后台每 0.4s 记录一次 (x, y, P) 供可视化与充电脱落监测。"""
        low_power_since: Optional[float] = None
        last_trail_t = time.time()
        while not self._bg_stop.is_set():
            try:
                if self.grbl.connected and not self.running:
                    self.grbl.query_status(timeout=0.25)

                now = time.time()
                p_snap = self.power.get_snapshot()
                # 只取本采样周期内真正新收到的样本最大值，避免网络批次间隔期间把单次脉冲重复刷成多行假高原
                p_new_max, new_cnt = self.power.get_max_since_received(last_trail_t)
                last_trail_t = now
                if new_cnt > 0:
                    p_now = p_new_max
                else:
                    p_now = p_snap["p_smooth"] if p_snap["p"] > 1.0 and not p_snap.get("plateau_active") else p_snap["p"]
                x_now, y_now = round(self.grbl.x, 2), round(self.grbl.y, 2)

                if self.running and self.start_time:
                    self.elapsed_sec = round(now - self.start_time, 1)

                # 记录轨迹点（运行中或充电中；注意：不在移动途中污染 best_point，避免公网延迟把脉冲错记给路过坐标！）
                if self.running or self.state == "CHARGING":
                    with self._lock:
                        self.visited_trail.append({
                            "x": x_now,
                            "y": y_now,
                            "p": round(p_now, 3),
                            "t": now,
                        })
                        self.experiment_rows.append({
                            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                            "elapsed_s": self.elapsed_sec,
                            "state": self.state,
                            "x_mm": x_now,
                            "y_mm": y_now,
                            "power_w": round(p_now, 3),
                            "voltage_v": p_snap["v"],
                            "current_ma": p_snap["i"],
                        })
                        if len(self.experiment_rows) > 10000:
                            self.experiment_rows = self.experiment_rows[-10000:]

                # 充电状态下监测手机是否被拿走
                if self.state == "CHARGING":
                    if p_now < 0.5:
                        if low_power_since is None:
                            low_power_since = now
                        elif now - low_power_since >= 4.0:
                            self.state = "IDLE"
                            self.state_detail = "检测到功率回落至基线（手机可能已拿走），已返回待命状态"
                            self.add_log("warn", "功率持续 < 0.5W，疑似手机已移走，结束当前充电监测")
                            low_power_since = None
                    else:
                        low_power_since = None
                else:
                    low_power_since = None
            except Exception:
                pass
            time.sleep(0.4)

    # ------------------------------------------------------------
    # 硬件连接与参数配置
    # ------------------------------------------------------------

    def update_config(self, updates: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            for k, v in updates.items():
                if k in self.config:
                    if isinstance(self.config[k], bool):
                        self.config[k] = bool(v)
                    elif isinstance(self.config[k], int):
                        self.config[k] = int(v)
                    elif isinstance(self.config[k], float):
                        self.config[k] = float(v)
                    else:
                        self.config[k] = str(v)

            # 保证边界合法
            if self.config["x_min"] >= self.config["x_max"]:
                self.config["x_min"], self.config["x_max"] = -30.0, 30.0
            if self.config["y_min"] >= self.config["y_max"]:
                self.config["y_min"], self.config["y_max"] = -30.0, 30.0

        self.grbl.set_bounds(
            self.config["x_min"], self.config["x_max"],
            self.config["y_min"], self.config["y_max"],
        )
        self.power.set_base_url(self.config["power_url"])

        if isinstance(self.grbl, MockGrblClient):
            self.grbl._speed_multiplier = max(0.5, min(10.0, float(self.config["sim_speed_x"])))
            if self.power.sim_mode:
                self.power.sim_phone_x = float(self.config["sim_phone_x"])
                self.power.sim_phone_y = float(self.config["sim_phone_y"])
                self.power.sim_ramp_tau = max(0.8, (20.0 / max(self.grbl._speed_multiplier, 1.0)) / 2.6)

        self._rebuild_coarse_preview()
        return dict(self.config)

    def connect_device(self, port: Optional[str] = None, baudrate: Optional[int] = None, sim_mode: Optional[bool] = None) -> Dict[str, Any]:
        if self.running:
            raise RuntimeError("请先停止正在运行的自动对准任务，再切换连接！")

        if port is not None:
            self.config["port"] = port
        if baudrate is not None:
            self.config["baudrate"] = int(baudrate)
        if sim_mode is not None:
            self.config["sim_mode"] = bool(sim_mode)

        try:
            self.grbl.disconnect()
        except Exception:
            pass

        if self.config["sim_mode"]:
            mock = MockGrblClient(log_cb=self.add_log)
            mock._speed_multiplier = max(0.5, min(10.0, float(self.config["sim_speed_x"])))
            self.grbl = mock
            self.grbl.set_bounds(
                self.config["x_min"], self.config["x_max"],
                self.config["y_min"], self.config["y_max"],
            )
            banner = self.grbl.connect("SIM", self.config["baudrate"])
            ramp_s = 20.0 / max(mock._speed_multiplier, 1.0)
            self.power.set_sim_mode(
                True,
                phone_x=float(self.config["sim_phone_x"]),
                phone_y=float(self.config["sim_phone_y"]),
                pos_getter=lambda: (self.grbl.x, self.grbl.y),
                ramp_sec=ramp_s,
            )
            self.add_log(
                "info",
                f"仿真手机放置在 ({self.config['sim_phone_x']}, {self.config['sim_phone_y']})，"
                f"倍速 {mock._speed_multiplier:.1f}x",
            )
        else:
            self.power.set_sim_mode(False)
            self.grbl = GrblClient(log_cb=self.add_log)
            self.grbl.set_bounds(
                self.config["x_min"], self.config["x_max"],
                self.config["y_min"], self.config["y_max"],
            )
            banner = self.grbl.connect(self.config["port"], self.config["baudrate"])

        self.state = "IDLE"
        self.state_detail = f"设备已连接 ({self.grbl.port_name})，准备就绪"
        return {"ok": True, "banner": banner, "port": self.grbl.port_name}

    def disconnect_device(self) -> None:
        self.stop_alignment()
        self.grbl.disconnect()
        if self.power.sim_mode:
            self.power.set_sim_mode(False)
        self.state = "IDLE"
        self.state_detail = "串口已断开"
        self.add_log("info", "已安全断开 XY 平台串口连接")

    # ------------------------------------------------------------
    # 手动操作接口（完整替代 GrblController.exe）
    # ------------------------------------------------------------

    def set_origin_zero(self) -> None:
        if self.running:
            raise RuntimeError("自动对准运行中，请先停止再设原点！")
        if not self.grbl.connected:
            raise RuntimeError("请先连接串口！")
        self.grbl.set_origin_here()
        with self._lock:
            self.visited_trail.clear()
            self.hit_point = None
            self.best_point = None
            self.final_charge_point = None

    def manual_jog(self, dx: float, dy: float) -> None:
        if self.running:
            raise RuntimeError("自动对准运行中，请先停止再手动微调！")
        if not self.grbl.connected:
            raise RuntimeError("请先连接串口！")
        _, cx, cy = self.grbl.query_status(timeout=0.3)
        tx = round(cx + dx, 2)
        ty = round(cy + dy, 2)
        feed = float(self.config["feed_rate"])
        res = self.grbl.move_to(tx, ty, feed=feed, wait_idle=False)
        if res == "out_of_bounds":
            raise RuntimeError(
                f"目标 ({tx}, {ty}) 超出安全移动范围 "
                f"X[{self.config['x_min']}, {self.config['x_max']}], "
                f"Y[{self.config['y_min']}, {self.config['y_max']}]！"
            )

    def manual_goto(self, x: float, y: float, feed: Optional[float] = None) -> None:
        if self.running:
            raise RuntimeError("自动对准运行中，请先停止再手动移动！")
        if not self.grbl.connected:
            raise RuntimeError("请先连接串口！")
        f = float(feed) if feed is not None else float(self.config["feed_rate"])
        res = self.grbl.move_to(x, y, feed=f, wait_idle=False)
        if res == "out_of_bounds":
            raise RuntimeError(f"目标 ({x:.1f}, {y:.1f}) 超出安全移动范围！")

    def send_raw_gcode(self, cmd: str) -> str:
        if self.running:
            raise RuntimeError("自动对准运行中，暂不允许发自定义 G 代码！")
        if not self.grbl.connected:
            raise RuntimeError("请先连接串口！")
        return self.grbl.send_gcode(cmd)

    def emergency_stop(self) -> None:
        """一键急停：立刻中止搜索线程 + 向 GRBL 发送 ! 瞬时刹停。"""
        self._abort_evt.set()
        self.running = False
        try:
            if self.grbl.connected:
                self.grbl.feed_hold()
        except Exception:
            pass
        self.state = "STOPPED"
        self.wait_remaining_sec = 0.0
        self.state_detail = "已触发紧急停止（滑台已刹停）。点击“解除暂停”或重新开始前请确认安全。"
        self.add_log("error", "⚠️ 已执行紧急停止 (E-STOP)！")

    def stop_alignment(self) -> None:
        """温和停止当前自动对准任务。"""
        if self.running:
            self._abort_evt.set()
            if self._worker_thread and self._worker_thread.is_alive():
                self._worker_thread.join(timeout=2.0)
            self.running = False
            self.wait_remaining_sec = 0.0
            self.state = "STOPPED"
            self.state_detail = "已手动停止自动对准"
            self.add_log("warn", "用户手动停止了自动对准任务")

    def resume_hold(self) -> None:
        if self.grbl.connected:
            self.grbl.ensure_not_holding()
            self.state = "IDLE"
            self.state_detail = "已解除暂停状态，滑台恢复待命"
            self.add_log("ok", "已解除 Feed Hold 暂停状态")

    # ------------------------------------------------------------
    # 核心：启动与执行自动螺旋对准状态机
    # ------------------------------------------------------------

    def start_alignment(self) -> None:
        if self.running:
            raise RuntimeError("自动对准已在运行中！")
        if not self.grbl.connected:
            raise RuntimeError("请先连接 XY 平台串口（或勾选仿真模式后连接）！")

        p_snap = self.power.get_snapshot()
        if not p_snap["online"]:
            self.add_log("warn", "⚠️ 功率数据源当前未在线，将在运行中持续尝试重连...")
        elif not p_snap["data_live"]:
            self.add_log("warn", "⚠️ 功率网页数据超过 6 秒未刷新，请确认电磁采集端正在上传！")

        self._abort_evt.clear()
        self.running = True
        self.start_time = time.time()
        self.elapsed_sec = 0.0
        self.wait_remaining_sec = 0.0
        self.wait_total_sec = 0.0
        with self._lock:
            self.visited_trail.clear()
            self.planned_fine_path = []
            self.hit_point = None
            self.best_point = None
            self.final_charge_point = None
            self.stationary_records = []
            self._cold_points = []
            self._lockout_reset_count = 0
            self._last_lockout_reset_t = 0.0
            self._consec_high_fails = 0
            self.experiment_rows = []

        self._rebuild_coarse_preview()
        self._worker_thread = threading.Thread(target=self._alignment_worker, daemon=True)
        self._worker_thread.start()

    def _update_best(self, x: float, y: float, p: float) -> None:
        if self.best_point is None or p > self.best_point[2]:
            self.best_point = (round(x, 2), round(y, 2), round(p, 3))

    def _is_aborted(self) -> bool:
        return self._abort_evt.is_set()

    def _record_stationary_point(
        self,
        x: float,
        y: float,
        peak_p: float,
        nz_dur: float,
        nz_peak: float,
        zone: str = "unknown",
    ) -> None:
        """只记录滑台完全静止停稳后的真实测量点与信号分区（cold_ping / hot_spike / silent_locked / plateau）。"""
        rx, ry = round(x, 2), round(y, 2)
        with self._lock:
            self.stationary_records.append({
                "x": rx,
                "y": ry,
                "peak_p": round(peak_p, 3),
                "nz_dur": round(nz_dur, 2),
                "nz_peak": round(nz_peak, 3),
                "zone": zone,
            })
            if zone == "cold_ping":
                self._cold_points.append((rx, ry))
        self._update_best(rx, ry, max(peak_p, nz_peak))

    def _compute_hot_core_centroid(self) -> Optional[Tuple[float, float, float, List[Tuple[float, float]]]]:
        """
        基于强脉冲点 + 被强脉冲环包围的“静默锁定点 (silent_locked)”，计算充电正中心加权质心！
        彻底解决测试3的典型物理现象：周围一圈 5~7.8W 尖峰、而正中心 (15.2, 12.6) 因 Qi 保护静默呈 0.07W！
        返回: (cx, cy, max_peak, enclosed_silent_points)
        """
        with self._lock:
            recs = list(self.stationary_records)
        if not recs:
            return None

        p_det = float(self.config["p_detect"])
        max_p = max(float(r["peak_p"]) for r in recs)
        if max_p <= p_det:
            return None

        thresh = max(p_det, max_p * 0.50)
        strong = [r for r in recs if r["peak_p"] >= thresh or r.get("zone") == "plateau" or r["nz_dur"] >= 1.2]
        if not strong:
            return None

        # 找出紧邻或被强耦合点（>=2.5W）包围的 silent_locked 点（它们极可能正好就是手机正中心！）
        very_strong = [r for r in recs if r["peak_p"] >= max(2.2, max_p * 0.45)]
        enclosed_silents: List[Tuple[float, float]] = []
        seen_s: List[Tuple[float, float]] = []
        for r in recs:
            if r.get("zone") != "silent_locked":
                continue
            sx, sy = float(r["x"]), float(r["y"])
            if any(math.hypot(sx - px, sy - py) < 0.8 for px, py in seen_s):
                continue
            near_cnt = sum(1 for sr in very_strong if math.hypot(sx - sr["x"], sy - sr["y"]) <= 5.2)
            near_best = any(
                sr["peak_p"] >= max_p * 0.85 and math.hypot(sx - sr["x"], sy - sr["y"]) <= 4.0
                for sr in very_strong
            )
            if near_cnt >= 2 or near_best:
                enclosed_silents.append((sx, sy))
                seen_s.append((sx, sy))

        w_sum = 0.0
        wx_sum = 0.0
        wy_sum = 0.0
        for r in strong:
            w = (float(r["peak_p"]) ** 2) * (3.5 if (r.get("zone") == "plateau" or r["nz_dur"] >= 1.2) else 1.0)
            w_sum += w
            wx_sum += w * float(r["x"])
            wy_sum += w * float(r["y"])

        # 给环心静默点赋予高权重，确保超密微距螺旋直奔强耦合环正中心
        silent_w = (max(max_p * 0.85, 3.0)) ** 2
        for sx, sy in enclosed_silents:
            w_sum += silent_w
            wx_sum += silent_w * sx
            wy_sum += silent_w * sy

        if w_sum <= 1e-6:
            return None
        cx = max(float(self.config["x_min"]), min(float(self.config["x_max"]), round(wx_sum / w_sum, 2)))
        cy = max(float(self.config["y_min"]), min(float(self.config["y_max"]), round(wy_sum / w_sum, 2)))
        return (cx, cy, max_p, enclosed_silents)

    def _check_charging_stable(self, since_local_t: float = 0.0) -> bool:
        """确认电功率已连续非零并稳定在充电阈值 (>=6.0W) 附近持续 2.5s。"""
        p_charge = float(self.config["p_charge"])
        hold = 1.1 if self.power.sim_mode else 2.5
        return self.power.is_power_stable_above(p_charge, hold_sec=hold, since_local_t=since_local_t)

    def _check_continuous_handshake(self, since_cap_t: float) -> Tuple[bool, float, float]:
        """
        核心物理判据（对齐用户两次手动高原实测图）：
        使用 detect_plateau 精准区分“0.55W~10W 扁平/爬升高原”与“单个山峰脉冲 (1.2s / 7.2s)”。
        返回: (是否触发充电高原, 高原持续秒数, 期间最高功率)
        """
        p_nz = float(self.config.get("p_nonzero", 0.35))
        speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0
        plat = self.power.detect_plateau(since_cap_t=since_cap_t, baseline_thresh=p_nz, speed_mult=speed_mult)
        peak_p, _ = self.power.get_max_since_local(since_cap_t, max_window_sec=14.0)
        is_plat = bool(plat["is_plateau"] > 0.5 and (plat["active"] > 0.5 or plat["best_dur"] >= 1.8))
        return (is_plat, max(plat["best_dur"], plat["cur_dur"]), max(peak_p, plat["best_peak"]))

    def _check_detected_since(self, since_local_t: float, window_sec: float = 3.0) -> Tuple[bool, float]:
        """全局螺旋灵敏检测：自 since_local_t 以来出现 >1W 脉冲 OR 出现 0.55W 扁平高原，均立即刹停！"""
        p_detect = float(self.config["p_detect"])
        max_p, _ = self.power.get_max_since_local(since_local_t, max_window_sec=window_sec)
        if max_p > p_detect:
            return (True, max_p)
        p_nz = float(self.config.get("p_nonzero", 0.35))
        speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0
        plat = self.power.detect_plateau(since_cap_t=max(since_local_t, time.time() - 5.0), baseline_thresh=p_nz, speed_mult=speed_mult)
        if plat["is_plateau"] > 0.5 and plat["active"] > 0.5:
            return (True, max(max_p, plat["best_peak"], plat["best_avg"]))
        return (False, max_p)

    def _perform_qi_lockout_reset(self, target_x: float, target_y: float, feed: float, reason: str) -> bool:
        """
        Qi 发射板保护静默锁定自动复位（模拟“手动移开再一放就行”的物理机制！）：
        当连续偏心强脉冲或核心区连续静默（0.066W 无 Ping）触发 Qi 15~38s 保护锁定时：
        1) 移至最近外围冷区（约 10~14mm，严格在 [-30,30] 安全范围内）；
        2) 等待 Qi 恢复正常 1.2s 低功率 Ping（标志锁定已彻底清除，约 2.5~4s）；
        3) 一步直达返回目标中心 (target_x, target_y)，干净发起全新握手！
        """
        speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0
        now = time.time()
        min_gap = 38.0 / max(speed_mult, 1.0)
        if self._lockout_reset_count >= 3 or (self._last_lockout_reset_t > 0 and now - self._last_lockout_reset_t < min_gap):
            return False

        cfg = self.config
        x_min, x_max = float(cfg["x_min"]), float(cfg["x_max"])
        y_min, y_max = float(cfg["y_min"]), float(cfg["y_max"])

        # 优先选择距离当前目标 8~16mm 内已知的冷区点
        rx, ry = None, None
        with self._lock:
            colds = list(self._cold_points)
        cands = [pt for pt in colds if 8.0 <= math.hypot(pt[0] - target_x, pt[1] - target_y) <= 17.0]
        if cands:
            cands.sort(key=lambda pt: math.hypot(pt[0] - target_x, pt[1] - target_y))
            rx, ry = cands[0]
        else:
            # 否则沿朝向原点方向撤出 14mm（若本身靠近原点则朝反向安全区撤出）
            vx, vy = -target_x, -target_y
            norm = math.hypot(vx, vy)
            if norm < 1.0:
                vx, vy, norm = -1.0, 0.0, 1.0
            rx = max(x_min, min(x_max, round(target_x + (vx / norm) * 14.0, 2)))
            ry = max(y_min, min(y_max, round(target_y + (vy / norm) * 14.0, 2)))
            if math.hypot(rx - target_x, ry - target_y) < 8.0:
                rx = max(x_min, min(x_max, round(target_x - (vx / norm) * 14.0, 2)))
                ry = max(y_min, min(y_max, round(target_y - (vy / norm) * 14.0, 2)))

        self._lockout_reset_count += 1
        self._last_lockout_reset_t = now
        self._consec_high_fails = 0

        self.add_log(
            "warn",
            f"🔄 [{reason}] 检测到 Qi 保护静默/多次偏心锁定，先撤至外围 ({rx:.1f}, {ry:.1f}) 唤醒 1.2s 正常 Ping，再干净直达 ({target_x:.1f}, {target_y:.1f})！",
        )
        self.state = "FINE_SPIRAL"
        self.state_detail = f"Qi 静默复位：先撤至外围 ({rx:.1f}, {ry:.1f}) 清除保护锁定..."
        self.grbl.move_to(rx, ry, feed=feed, wait_idle=True, interrupt_cb=self._is_aborted)
        if self._is_aborted():
            return False

        # 在外围停留直至捕获 >=2 次正常 Ping（确认 Qi 已解除锁定），最长等 5.5s
        t_out = time.time()
        cap_out = t_out + (0.10 if self.power.sim_mode else 0.25)
        max_wait_out = (5.5 / max(speed_mult, 1.0)) + (0.5 if self.power.sim_mode else 2.2)
        while time.time() - t_out < max_wait_out and not self._is_aborted():
            sig = self.power.classify_dwell_signal(since_cap_t=cap_out, ping_thresh=0.18, high_thresh=float(cfg["p_detect"]))
            if sig["ping_count"] >= 2:
                self.add_log("ok", f"✅ 外围已恢复正常 Ping ({int(sig['ping_count'])}次)，Qi 保护锁定已解除！立即干净直达目标点 ({target_x:.1f}, {target_y:.1f})")
                break
            time.sleep(0.2)

        if self._is_aborted():
            return False

        self.state_detail = f"Qi 已复位，正在干净直达核心点 ({target_x:.1f}, {target_y:.1f})..."
        self.grbl.move_to(target_x, target_y, feed=feed, wait_idle=True, interrupt_cb=self._is_aborted)
        return not self._is_aborted()

    def _probe_stationary_point(
        self,
        cx: float,
        cy: float,
        probe_sec: float,
        is_micro: bool = False,
        allow_silent_extend: bool = False,
        tag: str = "局部点",
    ) -> Dict[str, Any]:
        """
        智能三分区静止观测器（核心提速 + 零漏检引擎）：
        - 用每样本真实反推采样时间 cap_t（不再盲删抵达后前 2.5s！彻底杜绝 7.80W 峰值被截断！）
        - 捕获高原 (PLATEAU，即使起步仅 0.55W) -> 毫秒级冻结，返回 zone='plateau'
        - 捕获外围 1.2s 低功率 Ping (COLD_PING) -> 约 3.2s 采样跨度立刻退出，比旧版快 2 倍以上！
        - 捕获 >=2.0W 单峰脉冲并干净跌回基线 2.2s -> 立刻退出，不再干等剩余 6s！
        - 捕获纯平 0.066W 无 Ping (SILENT_LOCKED) -> 精准识别为核心区保护静默，绝不误判为冷区！
        """
        cfg = self.config
        p_detect = float(cfg["p_detect"])
        p_nz = float(cfg.get("p_nonzero", 0.35))
        speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0

        t_arrived = time.time()
        # 关键修复（测试4实锤）：真实模式下放宽 -0.20s 容差以吸收服务端 ageSec 抖动，
        # 彻底杜绝 9.99W 脉冲因 0.05s 边界误差被误判为静默而白等 16 秒！
        # （相邻 3.5mm 移动耗 2.1s，前一点脉冲远在 t_arrived - 2.1s，绝不串台）
        cap_cutoff = t_arrived - (0.05 if self.power.sim_mode else 0.20)
        cold_min_span = max(0.55 if self.power.sim_mode else 3.0, 3.0 / max(speed_mult, 1.0))
        spike_drop_hold = max(0.35 if self.power.sim_mode else 1.8, 1.8 / max(speed_mult, 1.0))
        target_span = max(0.75 if self.power.sim_mode else 2.0, probe_sec)
        silent_extra = max(0.6 if self.power.sim_mode else 4.0, 4.0 / max(speed_mult, 1.0))
        hard_wall_margin = 1.2 if self.power.sim_mode else 4.2
        silent_extended = False

        peak_here = 0.0
        nz_dur_here = 0.0
        nz_peak_here = 0.0
        zone = "unknown"
        charging_done = False

        while not self._is_aborted():
            now = time.time()
            wall_elapsed = now - t_arrived

            plat = self.power.detect_plateau(since_cap_t=cap_cutoff, baseline_thresh=p_nz, speed_mult=speed_mult)
            sig = self.power.classify_dwell_signal(
                since_cap_t=cap_cutoff,
                ping_thresh=0.18,
                high_thresh=1.0,          # 冷区 Ping 判定基准固定为 1.0W（外围 Ping 均 <1.0W）
                spike_early_thresh=1.5,   # >=1.5W 孤立单峰回落基线 1.8s 即刻速退！
                baseline_thresh=p_nz,
            )
            st_p = self.power.get_recent_power_stats(window_sec=2.5, since_local_t=cap_cutoff)
            p_cur = st_p["latest"] if st_p["count"] > 0 else self.power.get_snapshot()["p"]

            peak_here = max(peak_here, sig["max_p"], plat["best_peak"], p_cur if st_p["count"] > 0 else 0.0)
            nz_dur_here = max(nz_dur_here, plat["best_dur"], plat["cur_dur"])
            if plat["best_dur"] >= 0.8:
                nz_peak_here = max(nz_peak_here, plat["best_peak"])

            span = sig["span_sec"]
            rem = max(0.0, target_span - span)

            # 1) 已经直接稳定充电 >= p_charge！
            if self._check_charging_stable(since_local_t=cap_cutoff):
                zone = "plateau"
                charging_done = True
                self._record_stationary_point(cx, cy, peak_here, max(nz_dur_here, 3.0), peak_here, zone=zone)
                self._enter_charging_success(cx, cy, max(p_cur, st_p["avg"]))
                break

            # 2) 捕获充电“高原”！(含 0.55W 起步高原 & >1.2W 上升高原) -> 立刻停住转入 40s 爬升等待！
            if plat["is_plateau"] > 0.5 and (plat["active"] > 0.5 or plat["best_dur"] >= 1.8):
                zone = "plateau"
                self.add_log(
                    "ok",
                    f"🏔️ [{tag}] ({cx:.1f}, {cy:.1f}) 捕获充电高原！持续 {plat['best_dur']:.1f}s · 均值 {plat['best_avg']:.2f}W · 峰值 {plat['best_peak']:.2f}W",
                )
                break

            # 3) 外围冷区速退：>=3.0s 内连续 >=2 次 Ping 且全部 <1.0W（实测 100% 零误杀！）
            if span >= cold_min_span and sig["is_cold_periodic"] > 0.5 and plat["cur_dur"] < 0.4:
                zone = "cold_ping"
                break

            # 4) 偏心单峰速退：>=1.5W 单峰已干净跌回 0.066W 基线 >=1.8s（确认非高原，绝不干等！）
            if sig["low_since_high_sec"] >= spike_drop_hold and plat["cur_dur"] < 0.4:
                zone = "hot_spike"
                break

            # 5) 正常观测结束判断
            if span >= target_span or wall_elapsed >= (target_span + hard_wall_margin):
                if allow_silent_extend and not silent_extended and sig["is_silent"] > 0.5 and peak_here <= 0.20:
                    silent_extended = True
                    target_span += silent_extra
                    self.add_log(
                        "info",
                        f"⏳ [{tag}] ({cx:.1f}, {cy:.1f}) 呈纯平静默(0 Ping)，延长等待 +{silent_extra:.0f}s 候其唤醒...",
                    )
                    continue

                if sig["is_silent"] > 0.5 and peak_here <= 0.20:
                    zone = "silent_locked"
                elif peak_here >= 1.0:
                    zone = "hot_spike"
                elif sig["ping_count"] >= 2 and peak_here < 1.0:
                    zone = "cold_ping"
                else:
                    zone = "unknown"
                break

            # 实时状态栏反馈
            if sig["sample_count"] < 2:
                self.state_detail = f"{tag} ({cx:.1f}, {cy:.1f}) 已停稳，同步采样 ({wall_elapsed:.1f}s)..."
            elif sig["is_silent"] > 0.5 and span >= 2.5:
                self.state_detail = (
                    f"{tag} ({cx:.1f}, {cy:.1f}) 静默监听中 (0 Ping，剩余 {rem:.0f}s)..."
                )
            elif plat["cur_dur"] >= 0.6:
                self.state_detail = (
                    f"{tag} ({cx:.1f}, {cy:.1f}) 疑似高原抬升中 ({plat['cur_dur']:.1f}s)："
                    f"当前 {p_cur:.2f}W · 峰值 {peak_here:.2f}W"
                )
            else:
                self.state_detail = (
                    f"{tag} ({cx:.1f}, {cy:.1f}) 蛇形观测 ({rem:.0f}s)："
                    f"当前 {p_cur:.2f}W · 峰值 {peak_here:.2f}W · Ping {int(sig['ping_count'])}次"
                )
            time.sleep(0.18)

        return {
            "charging_done": charging_done,
            "zone": zone,
            "peak_p": peak_here,
            "nz_dur": nz_dur_here,
            "nz_peak": nz_peak_here,
            "cap_cutoff": cap_cutoff,
        }

    def _estimate_latency_compensated_point(self, cur_x: float, cur_y: float) -> Tuple[float, float]:
        """考虑公网上传约 1.5~2.5s 延迟，从轨迹历史中回溯对应时刻坐标作为脉冲真实位置。"""
        if self.power.sim_mode:
            return (round(cur_x, 2), round(cur_y, 2))
        lag = self.power.age_sec if self.power.age_sec is not None else 2.0
        lag = max(1.2, min(2.8, float(lag)))
        target_t = time.time() - lag
        with self._lock:
            trail = list(self.visited_trail)
        if not trail:
            return (round(cur_x, 2), round(cur_y, 2))
        closest = min(trail, key=lambda pt: abs(pt["t"] - target_t))
        return (round(closest["x"], 2), round(closest["y"], 2))

    def _enter_charging_success(self, x: float, y: float, p: float) -> None:
        self.final_charge_point = (round(x, 2), round(y, 2), round(p, 3))
        self._update_best(x, y, p)
        self.state = "CHARGING"
        self.running = False
        self.wait_remaining_sec = 0.0
        self.elapsed_sec = round(time.time() - (self.start_time or time.time()), 1)
        self.state_detail = (
            f"⚡ 对准成功！已稳定充电：坐标 ({x:.1f}, {y:.1f}) mm，"
            f"稳定功率 {p:.2f} W（总耗时 {self.elapsed_sec:.1f} s）"
        )
        self.add_log("ok", self.state_detail)

    def _wait_for_power_ramp(
        self,
        label: str,
        max_wait_sec: float,
        allow_early_drop_exit: bool = True,
        fresh_since_t: float = 0.0,
    ) -> Tuple[bool, float, float]:
        """
        阶段 2：检测到【连续非零握手】后，在该静止点大幅延长停留时间（默认 40s），
        耐心等待电功率像实测图3一样逐渐攀升并稳定在 >= p_charge (6.0W)！
        返回: (是否成功稳定充电, 期间峰值功率, 最长连续非零秒数)
        """
        p_charge = float(self.config["p_charge"])
        p_nz = float(self.config.get("p_nonzero", 0.35))
        speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0
        effective_wait = max_wait_sec / max(speed_mult, 1.0)
        grace_max = 12.0 / max(speed_mult, 1.0)
        # 若高原中断并彻底回落基线持续 7.0s，提前结束等待免干耗（放宽到 7.0s 以容忍图2起步期的 1~2s 停顿）
        drop_exit_hold = max(2.2, 7.0 / max(speed_mult, 1.0))

        self.state = "WAIT_RAMP"
        self.wait_total_sec = effective_wait
        t_start = time.time()
        mark_t = fresh_since_t if fresh_since_t > 0 else (t_start if self.power.sim_mode else t_start + 0.25)
        deadline = t_start + effective_wait
        extended = False
        low_since: Optional[float] = None
        peak_during_wait = 0.0
        best_nz_dur = 0.0

        _, cx, cy = self.grbl.query_status(timeout=0.35)
        self.add_log(
            "warn",
            f"[{label}] 坐标 ({cx:.1f}, {cy:.1f}) 已捕获充电高原！锁定不动等待功率攀升至稳定 ≥{p_charge:.1f}W（最长 {effective_wait:.0f}s）...",
        )

        while not self._is_aborted():
            now = time.time()
            rem = max(0.0, deadline - now)
            self.wait_remaining_sec = round(rem, 1)

            eff_mark = min(now, mark_t)
            stats = self.power.get_recent_power_stats(window_sec=4.0, since_local_t=eff_mark)
            cur_nz = self.power.get_continuous_nonzero_sec(baseline_thresh=p_nz, since_local_t=eff_mark)
            max_nz_dur, _ = self.power.get_max_continuous_run_since(eff_mark, baseline_thresh=p_nz)
            best_nz_dur = max(best_nz_dur, cur_nz, max_nz_dur)
            recent_peak, _ = self.power.get_max_since_local(eff_mark, max_window_sec=4.0)

            p_now = stats["latest"] if stats["count"] > 0 else self.power.get_snapshot()["p"]
            peak_during_wait = max(peak_during_wait, p_now, recent_peak)

            self.state_detail = (
                f"连续非零握手 ({cur_nz:.1f}s)！停在 ({cx:.1f}, {cy:.1f}) 等待爬升："
                f"当前 {p_now:.2f} W / 目标稳定 ≥{p_charge:.1f} W（剩余 {rem:.0f}s）"
            )

            # 1) 确认稳定进入充电带 (>=6.0W)！
            if self._check_charging_stable(since_local_t=eff_mark):
                self._enter_charging_success(cx, cy, max(p_now, stats["avg"]))
                return (True, peak_during_wait, best_nz_dur)

            # 2) 如果连续非零后来中断并持续掉回基线 (<0.4W) 超过 6.5s，说明仅是边缘短暂握手，提前去附近微调
            if allow_early_drop_exit and (now - t_start) >= max(2.0, 5.0 / max(speed_mult, 1.0)):
                if cur_nz == 0.0 and p_now <= p_nz:
                    if low_since is None:
                        low_since = now
                    elif (now - low_since) >= drop_exit_hold:
                        self.add_log(
                            "warn",
                            f"[{label}] 连续非零已断开并回落基线 {drop_exit_hold:.0f}s（峰值 {peak_during_wait:.2f}W），提前结束等待继续精搜",
                        )
                        self.wait_remaining_sec = 0.0
                        return (False, peak_during_wait, best_nz_dur)
                else:
                    low_since = None

            # 3) 临近 40s 超时时，如果依然保持连续非零且仍在攀升（或功率已较高），自动宽限 +12s！
            if now >= deadline:
                still_alive = cur_nz >= 2.0 and (p_now >= p_charge * 0.65 or stats["slope"] > 0.04)
                if not extended and still_alive:
                    extended = True
                    deadline = now + grace_max
                    self.wait_total_sec += grace_max
                    self.add_log(
                        "info",
                        f"功率保持连续非零 ({p_now:.2f}W, +{stats['slope']:.2f}W/s)，自动再延长等待 {grace_max:.0f}s...",
                    )
                else:
                    self.add_log(
                        "warn",
                        f"[{label}] 等待结束仍未稳定 ≥{p_charge:.1f}W（当前 {p_now:.2f}W，峰值 {peak_during_wait:.2f}W，连续非零 {best_nz_dur:.1f}s）",
                    )
                    self.wait_remaining_sec = 0.0
                    return (False, peak_during_wait, best_nz_dur)

            time.sleep(0.25)

        self.wait_remaining_sec = 0.0
        return (False, peak_during_wait, best_nz_dur)

    def _run_local_fine_spiral(
        self,
        center_x: float,
        center_y: float,
        radius: float,
        step: float,
        round_idx: int,
        feed: float,
        p_detect: float,
        p_charge: float,
        wait_sec: float,
        probe_sec: float,
        visited_local: Optional[List[Tuple[float, float]]] = None,
        center_base_p: float = 0.0,
        allow_recenter: bool = True,
        is_micro: bool = False,
        priority_points: Optional[List[Tuple[float, float]]] = None,
        recenter_delta: float = 1.0,
        recenter_min_p: float = 2.2,
        exit_on_strong_p: float = 0.0,
    ) -> Tuple[bool, Optional[Tuple[float, float, float]], bool]:
        """
        执行一轮局部精细螺旋 / 超密微距螺旋搜索（v4 三分区智能引擎）：
        - 冷区 (1.2s 规律低 Ping): 3.2s 立刻跳过，杜绝在冷区空转数分钟；
        - 偏心单峰 (>=2.0W 立刻回落): 确认单峰后 2.2s 立刻离开，准确记下峰值（绝不截断抵达后峰值）；
        - 充电高原 (0.55W+ 扁平/上升平台): 毫秒级停住，转入 40s 爬升等待直达稳定充电；
        - 核心静默 (0.066W 无 Ping): 绝不误判为冷区！微距阶段自动延长等待；若连续 2 点静默自动触发 Qi 复位再重测！
        """
        cfg = self.config
        if visited_local is None:
            visited_local = []

        raw_pts = generate_local_grid_spiral(
            cx=center_x,
            cy=center_y,
            max_radius=radius,
            step=step,
            x_min=float(cfg["x_min"]),
            x_max=float(cfg["x_max"]),
            y_min=float(cfg["y_min"]),
            y_max=float(cfg["y_max"]),
        )
        # 优先将圆心及环心静默点排在最前面
        head_pts: List[Tuple[float, float]] = [(round(center_x, 2), round(center_y, 2))]
        if priority_points:
            for px, py in priority_points:
                head_pts.append((round(px, 2), round(py, 2)))
        raw_pts = head_pts + raw_pts

        min_sep = max(0.85, step * 0.62)
        fine_pts: List[Tuple[float, float]] = []
        for px, py in raw_pts:
            if any(math.hypot(px - vx, py - vy) < min_sep for vx, vy in visited_local):
                continue
            if any(math.hypot(px - vx, py - vy) < min_sep for vx, vy in fine_pts):
                continue
            fine_pts.append((px, py))

        self.planned_fine_path = [(round(center_x, 2), round(center_y, 2))] + fine_pts
        stage_name = "超密微距螺旋" if is_micro else f"第 {round_idx} 轮局部定位"
        self.add_log(
            "info",
            f"启动{stage_name}：圆心 ({center_x:.1f}, {center_y:.1f}) [基准 {center_base_p:.2f}W]，"
            f"半径 {radius:.1f}mm / 步距 {step:.1f}mm，待测 {len(fine_pts)} 点",
        )

        round_best: Optional[Tuple[float, float, float]] = None
        consec_silent_here = 0

        for idx, (fx, fy) in enumerate(fine_pts):
            if self._is_aborted():
                return (False, round_best, False)

            self.state = "FINE_SPIRAL"
            best_txt = f"{self.best_point[2]:.2f} W" if self.best_point else "--"
            self.state_detail = (
                f"{stage_name} ({idx + 1}/{len(fine_pts)})："
                f"移向 ({fx:.1f}, {fy:.1f}) mm（静止最高 {best_txt}）"
            )

            self.grbl.move_to(fx, fy, feed=feed, wait_idle=True, interrupt_cb=self._is_aborted)
            if self._is_aborted():
                return (False, round_best, False)

            _, cx, cy = self.grbl.query_status(timeout=0.35)

            res = self._probe_stationary_point(
                cx,
                cy,
                probe_sec=probe_sec,
                is_micro=is_micro,
                allow_silent_extend=is_micro,
                tag="微距点" if is_micro else "局部点",
            )
            if self._is_aborted():
                return (False, round_best, False)
            if res["charging_done"]:
                return (True, (round(cx, 2), round(cy, 2), round(res["peak_p"], 3)), False)

            zone = res["zone"]
            peak_here = res["peak_p"]
            nz_dur_here = res["nz_dur"]
            nz_peak_here = res["nz_peak"]

            # 关键：静默锁定点绝不加入已测黑名单，防止核心区被永久跳过！
            if zone != "silent_locked":
                visited_local.append((round(cx, 2), round(cy, 2)))

            # 若在微距核心区连续 2 点出现纯平静默 (0 Ping)，触发 Qi 保护锁定复位并立即干净重测当前点！
            if zone == "silent_locked":
                consec_silent_here += 1
                self.add_log(
                    "warn",
                    f"🔇 静止点 ({cx:.1f}, {cy:.1f}) 全程静默(0 Ping，连续第 {consec_silent_here} 点)，标记为核心静默区（绝不跳过）",
                )
                if is_micro and consec_silent_here >= 2:
                    if self._perform_qi_lockout_reset(cx, cy, feed, reason="核心区连续静默锁定"):
                        consec_silent_here = 0
                        res = self._probe_stationary_point(
                            cx,
                            cy,
                            probe_sec=probe_sec,
                            is_micro=True,
                            allow_silent_extend=True,
                            tag="复位重测点",
                        )
                        if self._is_aborted():
                            return (False, round_best, False)
                        if res["charging_done"]:
                            return (True, (round(cx, 2), round(cy, 2), round(res["peak_p"], 3)), False)
                        zone = res["zone"]
                        peak_here = max(peak_here, res["peak_p"])
                        nz_dur_here = max(nz_dur_here, res["nz_dur"])
                        nz_peak_here = max(nz_peak_here, res["nz_peak"])
                        if zone != "silent_locked":
                            visited_local.append((round(cx, 2), round(cy, 2)))
            else:
                consec_silent_here = 0

            # 若捕获充电高原 -> 立刻锁定原地进入 40s 爬升等待！
            if zone == "plateau":
                self._consec_high_fails = 0
                ok, wait_peak, wait_nz = self._wait_for_power_ramp(
                    f"{'微距点' if is_micro else '局部点'}({cx:.1f},{cy:.1f})",
                    wait_sec,
                    allow_early_drop_exit=True,
                    fresh_since_t=res["cap_cutoff"],
                )
                peak_here = max(peak_here, wait_peak)
                nz_dur_here = max(nz_dur_here, wait_nz)
                nz_peak_here = max(nz_peak_here, wait_peak)
                self._record_stationary_point(cx, cy, peak_here, nz_dur_here, nz_peak_here, zone="plateau")
                if ok:
                    return (True, (round(cx, 2), round(cy, 2), round(peak_here, 3)), False)
            else:
                self._record_stationary_point(cx, cy, peak_here, nz_dur_here, nz_peak_here, zone=zone)
                if zone == "cold_ping":
                    self._consec_high_fails = 0
                elif zone == "hot_spike":
                    if peak_here >= 2.5:
                        self._consec_high_fails += 1
                    self.add_log(
                        "info",
                        f"静止点 ({cx:.1f}, {cy:.1f}) 为偏心单峰 {peak_here:.2f}W（非高原），速记后继续逼近正中心",
                    )

            if round_best is None or peak_here > round_best[2]:
                round_best = (round(cx, 2), round(cy, 2), round(peak_here, 3))

            # 动态追峰爬坡：发现显著更强的静止脉冲，或在大半径定位中命中强耦合核心 (>=exit_on_strong_p) 时，立刻迁心/切入紧凑爬坡！
            if (
                allow_recenter
                and math.hypot(cx - center_x, cy - center_y) >= max(1.5, step * 0.55)
                and (
                    (peak_here >= center_base_p + recenter_delta and peak_here >= recenter_min_p)
                    or (exit_on_strong_p > 0.0 and peak_here >= exit_on_strong_p)
                    or (peak_here >= 3.5 and center_base_p < 3.0)
                    or (zone == "plateau" and nz_dur_here >= 1.5)
                )
            ):
                self.add_log(
                    "ok",
                    f"📈 静止点 ({cx:.1f}, {cy:.1f}) 命中强耦合区 {peak_here:.2f}W，立刻收缩聚焦核心区！",
                )
                return (False, (round(cx, 2), round(cy, 2), round(peak_here, 3)), True)

        return (False, round_best, False)

    def _run_serpentine_scan(
        self,
        rows: List[List[Tuple[float, float]]],
        visited_all: List[Tuple[float, float]],
        min_sep: float,
        pass_label: str,
        feed: float,
        wait_sec: float,
        probe_sec: float,
        allow_row_trim: bool = True,
        allow_silent_extend: bool = False,
    ) -> bool:
        """
        有序“弓字形（蛇形）”零重复大面积扫描执行器（v5 核心）：
        - 严格逐行往返推进，彻底消除杂乱折返与重复走点；
        - 绝不因遇到某处 8~10W 偏心单峰（假高峰）而把自己锁死在小框里，坚持横扫整片大区域直达真高原；
        - 外围冷区 3.0s 速退、单峰回落 1.8s 速退、空桌面行尾 (<0.42W 连出2点) 自动提前换行；
        - 仅在核心区连续 3 点完全静默 (0 Ping) 时执行一次干净 Qi 复位并继续扫描，绝不乱跳旧点。
        """
        # 过滤掉已访问点，生成干净可视化路径预览
        filtered_rows: List[List[Tuple[float, float]]] = []
        preview_pts: List[Tuple[float, float]] = []
        for row in rows:
            clean_row: List[Tuple[float, float]] = []
            for px, py in row:
                if any(math.hypot(px - vx, py - vy) < min_sep for vx, vy in visited_all):
                    continue
                if any(math.hypot(px - vx, py - vy) < min_sep for vx, vy in preview_pts):
                    continue
                clean_row.append((px, py))
                preview_pts.append((px, py))
            if clean_row:
                filtered_rows.append(clean_row)

        if not filtered_rows:
            return False

        self.planned_fine_path = preview_pts
        total_pts = len(preview_pts)
        self.add_log(
            "info",
            f"🐍 启动{pass_label}：共 {len(filtered_rows)} 行 / {total_pts} 个全新驻点（零重复走位，遇充电高原立刻锁定）",
        )

        done_cnt = 0
        consec_silent = 0

        for r_idx, row in enumerate(filtered_rows):
            if self._is_aborted():
                return False

            row_saw_signal = False
            row_consec_deep_cold = 0

            for p_idx, (fx, fy) in enumerate(row):
                if self._is_aborted():
                    return False

                # 运行期再次校验全局零重复
                if any(math.hypot(fx - vx, fy - vy) < min_sep for vx, vy in visited_all):
                    continue

                done_cnt += 1
                self.state = "FINE_SPIRAL"
                best_txt = f"{self.best_point[2]:.2f} W" if self.best_point else "--"
                self.state_detail = (
                    f"{pass_label} 第{r_idx + 1}/{len(filtered_rows)}行 ({done_cnt}/{total_pts})："
                    f"移向 ({fx:.1f}, {fy:.1f}) mm（峰值 {best_txt}）"
                )

                self.grbl.move_to(fx, fy, feed=feed, wait_idle=True, interrupt_cb=self._is_aborted)
                if self._is_aborted():
                    return False

                _, cx, cy = self.grbl.query_status(timeout=0.35)
                visited_all.append((round(cx, 2), round(cy, 2)))

                res = self._probe_stationary_point(
                    cx,
                    cy,
                    probe_sec=probe_sec,
                    is_micro=allow_silent_extend,
                    allow_silent_extend=allow_silent_extend,
                    tag=pass_label,
                )
                if self._is_aborted():
                    return False
                if res["charging_done"]:
                    return True

                zone = res["zone"]
                peak_here = res["peak_p"]
                nz_dur_here = res["nz_dur"]
                nz_peak_here = res["nz_peak"]

                # 若核心区连续 3 点完全静默 (0 Ping)，说明 Qi 锁死，做一次干净复位并就地重测
                if zone == "silent_locked":
                    consec_silent += 1
                    row_saw_signal = True
                    row_consec_deep_cold = 0
                    self.add_log(
                        "info",
                        f"🔇 ({cx:.1f}, {cy:.1f}) 静默监听无 Ping（连续第 {consec_silent} 点），继续推进",
                    )
                    if consec_silent >= 3:
                        if self._perform_qi_lockout_reset(cx, cy, feed, reason="蛇形区连续3点静默锁定"):
                            consec_silent = 0
                            res = self._probe_stationary_point(
                                cx,
                                cy,
                                probe_sec=probe_sec,
                                is_micro=True,
                                allow_silent_extend=True,
                                tag="复位重测",
                            )
                            if self._is_aborted():
                                return False
                            if res["charging_done"]:
                                return True
                            zone = res["zone"]
                            peak_here = max(peak_here, res["peak_p"])
                            nz_dur_here = max(nz_dur_here, res["nz_dur"])
                            nz_peak_here = max(nz_peak_here, res["nz_peak"])
                else:
                    consec_silent = 0

                # 捕获真正充电高原 -> 立刻停止蛇形，原地等待爬升至稳定充电！
                if zone == "plateau":
                    self._consec_high_fails = 0
                    ok, wait_peak, wait_nz = self._wait_for_power_ramp(
                        f"{pass_label}({cx:.1f},{cy:.1f})",
                        wait_sec,
                        allow_early_drop_exit=True,
                        fresh_since_t=res["cap_cutoff"],
                    )
                    peak_here = max(peak_here, wait_peak)
                    nz_dur_here = max(nz_dur_here, wait_nz)
                    nz_peak_here = max(nz_peak_here, wait_peak)
                    self._record_stationary_point(cx, cy, peak_here, nz_dur_here, nz_peak_here, zone="plateau")
                    if ok:
                        return True
                    row_saw_signal = True
                    row_consec_deep_cold = 0
                else:
                    self._record_stationary_point(cx, cy, peak_here, nz_dur_here, nz_peak_here, zone=zone)
                    if zone == "hot_spike":
                        row_saw_signal = True
                        row_consec_deep_cold = 0
                        self.add_log(
                            "info",
                            f"⚡ ({cx:.1f}, {cy:.1f}) 为单峰 {peak_here:.2f}W（非高原），不恋战，继续蛇形推进",
                        )
                    elif zone == "cold_ping" and peak_here < 0.42:
                        row_consec_deep_cold += 1
                        # 本行已越过手机区且连续 2 点跌至空桌面基线 (<0.42W)，提前换行省时！
                        if allow_row_trim and row_saw_signal and row_consec_deep_cold >= 2 and p_idx >= 3 and p_idx < len(row) - 1:
                            self.add_log(
                                "info",
                                f"↩ 第 {r_idx + 1} 行已驶出手机外缘（连续2点 <0.42W），提前折返进入下一行",
                            )
                            break
                    else:
                        row_consec_deep_cold = 0
                        if peak_here >= 0.80:
                            row_saw_signal = True

        return False

    def _alignment_worker(self) -> None:
        try:
            cfg = dict(self.config)
            feed = float(cfg["feed_rate"])
            p_detect = float(cfg["p_detect"])
            p_charge = float(cfg["p_charge"])
            wait_sec = float(cfg["wait_ramp_sec"])
            speed_mult = self.grbl._speed_multiplier if isinstance(self.grbl, MockGrblClient) else 1.0
            probe_sec = float(cfg["fine_probe_sec"]) / max(speed_mult, 1.0)
            fine_radius = max(6.0, float(cfg.get("fine_radius", 15.0)))
            fine_step = max(1.5, min(6.0, float(cfg.get("fine_step", 3.5))))
            outward_shift = max(0.0, min(10.0, float(cfg.get("outward_shift", 4.0))))

            # 全局统一已测点列表（彻底杜绝重复走回头路！）
            visited_all: List[Tuple[float, float]] = []

            # 0. 初始化原点 (0, 0)
            if cfg["zero_on_start"]:
                self.grbl.set_origin_here()
            else:
                self.grbl.ensure_not_holding()
                self.grbl.send_gcode("G90", quiet=True)

            # 1. 检查起点 (0, 0) 是否已经直接对准或感应到手机
            self.state = "COARSE_SPIRAL"
            self.state_detail = "检查初始位置 (0.0, 0.0) 的实时功率..."
            t_check0 = time.time()
            time.sleep(1.2 if not self.power.sim_mode else 0.35)
            hit0, p0_max = self._check_detected_since(t_check0, window_sec=2.5)
            p0_now = max(self.power.get_snapshot()["p"], p0_max)

            found_hit = False
            hit_center: Optional[Tuple[float, float]] = None
            hit_peak_val = 0.0
            weak_hit_fallback: Optional[Tuple[float, float, float]] = None  # 若全程未达 p_detect(2W)，回退记录 >1W 弱感应点

            if self._check_charging_stable():
                self._record_stationary_point(self.grbl.x, self.grbl.y, p0_now, 3.0, p0_now, zone="plateau")
                self._enter_charging_success(self.grbl.x, self.grbl.y, p0_now)
                return
            if hit0:
                self.hit_point = (round(self.grbl.x, 2), round(self.grbl.y, 2))
                hit_center = self.hit_point
                hit_peak_val = p0_now
                found_hit = True
                visited_all.append(self.hit_point)
                res0 = self._probe_stationary_point(
                    self.grbl.x, self.grbl.y, probe_sec=min(probe_sec, 6.0 / max(speed_mult, 1.0)), tag="起点"
                )
                if self._is_aborted() or res0["charging_done"]:
                    return
                if res0["zone"] == "plateau":
                    ok0, wp0, wnz0 = self._wait_for_power_ramp("起点", wait_sec, fresh_since_t=res0["cap_cutoff"])
                    self._record_stationary_point(self.grbl.x, self.grbl.y, max(p0_now, wp0), wnz0, wp0, zone="plateau")
                    if ok0:
                        return
                else:
                    self._record_stationary_point(self.grbl.x, self.grbl.y, max(p0_now, res0["peak_p"]), res0["nz_dur"], res0["nz_peak"], zone=res0["zone"])

            # 2. 阶段 1：全局阿基米德螺旋搜索（默认阈值提高至 >2.0W 或出现充电高原再刹停，避免 16mm 外缘过早停下！）
            if not found_hit and not self._is_aborted():
                self.state = "COARSE_SPIRAL"
                coarse_t0 = time.time()
                self.add_log(
                    "info",
                    f"开始全局螺旋搜索：范围 X[{cfg['x_min']},{cfg['x_max']}] Y[{cfg['y_min']},{cfg['y_max']}]，"
                    f"速度 F{feed:.0f}，感应阈值 >{p_detect:.1f}W（或发现充电高原立即刹停，全程自动记录 >1W 兜底点）",
                )

                for idx, (tx, ty) in enumerate(self.planned_coarse_path):
                    if self._is_aborted():
                        return

                    p_now = self.power.get_snapshot()["p"]
                    self.state_detail = (
                        f"全局螺旋搜索中 ({idx + 1}/{len(self.planned_coarse_path)})："
                        f"目标 ({tx:.1f}, {ty:.1f}) mm · 当前功率 {p_now:.2f} W"
                    )

                    hit_trigger = {"kind": "", "peak": 0.0}

                    def _interrupt_check() -> bool:
                        if self._is_aborted():
                            hit_trigger["kind"] = "abort"
                            return True
                        detected, pk = self._check_detected_since(coarse_t0, window_sec=3.0)
                        if detected:
                            hit_trigger["kind"] = "detect"
                            hit_trigger["peak"] = pk
                            return True
                        return False

                    res = self.grbl.move_to(
                        tx, ty, feed=feed, wait_idle=True, interrupt_cb=_interrupt_check
                    )
                    _, cx, cy = self.grbl.query_status(timeout=0.35)
                    detected_after, pk_after = self._check_detected_since(coarse_t0, window_sec=3.0)
                    p_peak = max(hit_trigger["peak"], pk_after, self.power.get_snapshot()["p"])

                    # 沿途默默记录 >1.0W 的最高弱点，防止手机信号整体偏弱时漏检
                    if p_peak > 1.0 and (weak_hit_fallback is None or p_peak > weak_hit_fallback[2]):
                        wx, wy = self._estimate_latency_compensated_point(cx, cy)
                        weak_hit_fallback = (wx, wy, round(p_peak, 3))

                    if self._is_aborted():
                        return

                    if res == "interrupted" or hit_trigger["kind"] == "detect" or detected_after:
                        comp_x, comp_y = self._estimate_latency_compensated_point(cx, cy)
                        self.hit_point = (comp_x, comp_y)
                        hit_center = (comp_x, comp_y)
                        hit_peak_val = p_peak
                        found_hit = True
                        visited_all.append((round(cx, 2), round(cy, 2)))
                        self.add_log(
                            "warn",
                            f"🎯 检测到强信号 {p_peak:.2f}W (>{p_detect:.1f}W)！已刹停于 ({cx:.1f}, {cy:.1f})，"
                            f"补偿感应点 ({comp_x:.1f}, {comp_y:.1f})，快速确认是否为充电高原...",
                        )
                        res_hit = self._probe_stationary_point(
                            cx,
                            cy,
                            probe_sec=min(probe_sec, 5.5 / max(speed_mult, 1.0)),
                            is_micro=False,
                            allow_silent_extend=False,
                            tag="命中点",
                        )
                        if self._is_aborted() or res_hit["charging_done"]:
                            return

                        if res_hit["zone"] == "plateau":
                            ok, wp, wnz = self._wait_for_power_ramp("全局命中点", wait_sec, fresh_since_t=res_hit["cap_cutoff"])
                            self._record_stationary_point(cx, cy, max(p_peak, wp), wnz, wp, zone="plateau")
                            if ok:
                                return
                        else:
                            self._record_stationary_point(comp_x, comp_y, max(p_peak, res_hit["peak_p"]), res_hit["nz_dur"], res_hit["nz_peak"], zone=res_hit["zone"])
                            self.add_log("info", "命中点为偏心单峰（非高原），立即启动大范围有序蛇形（弓字形）精搜！")
                        break

                # 若全程未超过 p_detect (2.0W) 但沿途见过 >1.0W 弱感应点，自动回退启用该兜底点！
                if not found_hit and weak_hit_fallback and not self._is_aborted():
                    wx, wy, wp = weak_hit_fallback
                    self.hit_point = (wx, wy)
                    hit_center = (wx, wy)
                    hit_peak_val = wp
                    found_hit = True
                    self.add_log(
                        "warn",
                        f"全局螺旋未超过 {p_detect:.1f}W，自动回退至沿途最强弱感应点 ({wx:.1f}, {wy:.1f}) [{wp:.2f}W] 启动蛇形精搜！",
                    )

            if self._is_aborted():
                return

            # 3. 阶段 2：大范围有序双翼蛇形扫描（零重复、不锁死假高峰、外扩覆盖 30mm x 30mm！）
            if found_hit and not self._is_aborted():
                hx, hy = hit_center or (self.grbl.x, self.grbl.y)

                # 计算大螺旋的外扩径向单位向量（从 (0,0) 指向命中点）：
                # 3 次实测 100% 验证：大螺旋总先撞到手机内缘，真充电中心普遍位于命中点更外侧！
                r_hit = math.hypot(hx, hy)
                if r_hit >= 2.5:
                    out_dx, out_dy = hx / r_hit, hy / r_hit
                    box_cx = hx + out_dx * outward_shift
                    box_cy = hy + out_dy * outward_shift
                else:
                    out_dx, out_dy = 1.0, 0.0
                    box_cx, box_cy = hx, hy

                x_min, x_max = float(cfg["x_min"]), float(cfg["x_max"])
                y_min, y_max = float(cfg["y_min"]), float(cfg["y_max"])
                box_x_lo = max(x_min, box_cx - fine_radius)
                box_x_hi = min(x_max, box_cx + fine_radius)
                box_y_lo = max(y_min, box_cy - fine_radius)
                box_y_hi = min(y_max, box_cy + fine_radius)

                self.add_log(
                    "ok",
                    f"🗺️ 规划第 1 趟蛇形扫描区：X[{box_x_lo:.1f}, {box_x_hi:.1f}] · Y[{box_y_lo:.1f}, {box_y_hi:.1f}] mm"
                    f"（步距 {fine_step:.1f}mm，外扩偏置 {outward_shift:.1f}mm，零重复走位）",
                )

                # 3.1 第 1 趟：整齐双翼蛇形扫描（覆盖整片 30x30mm 区域，首行直接从命中点朝外扩方向切入！）
                rows_pass1 = generate_serpentine_rows(
                    x_lo=box_x_lo,
                    x_hi=box_x_hi,
                    y_lo=box_y_lo,
                    y_hi=box_y_hi,
                    step=fine_step,
                    x_min=x_min,
                    x_max=x_max,
                    y_min=y_min,
                    y_max=y_max,
                    anchor_x=hx,
                    anchor_y=hy,
                    outward_dx=out_dx,
                    outward_dy=out_dy,
                    half_shift=False,
                )
                ok_p1 = self._run_serpentine_scan(
                    rows=rows_pass1,
                    visited_all=visited_all,
                    min_sep=max(1.2, fine_step * 0.55),
                    pass_label="蛇形精搜",
                    feed=feed,
                    wait_sec=wait_sec,
                    probe_sec=probe_sec,
                    allow_row_trim=True,
                    allow_silent_extend=False,
                )
                if ok_p1 or self._is_aborted():
                    return

                # 3.2 第 2 趟（仅第 1 趟未充上时触发）：对整片热区做【半步错位加密蛇形】(+step/2, +step/2)！
                #     数学保证与第 1 趟 0 点重合，把整个强耦合区最大网格盲区压至 step/2 (1.75mm)！
                with self._lock:
                    hot_recs = [
                        r for r in self.stationary_records
                        if r["peak_p"] >= 1.2 or r.get("zone") in ("silent_locked", "plateau")
                    ]
                if hot_recs:
                    pad = fine_step + 1.5
                    h_x_lo = max(x_min, min(r["x"] for r in hot_recs) - pad)
                    h_x_hi = min(x_max, max(r["x"] for r in hot_recs) + pad)
                    h_y_lo = max(y_min, min(r["y"] for r in hot_recs) - pad)
                    h_y_hi = min(y_max, max(r["y"] for r in hot_recs) + pad)
                else:
                    h_x_lo, h_x_hi, h_y_lo, h_y_hi = box_x_lo, box_x_hi, box_y_lo, box_y_hi

                self.add_log(
                    "ok",
                    f"🔬 第 1 趟未出现稳定高原，启动第 2 趟半步错位加密蛇形（等效 {fine_step * 0.5:.2f}mm 密距，零重复点）："
                    f"X[{h_x_lo:.1f}, {h_x_hi:.1f}] · Y[{h_y_lo:.1f}, {h_y_hi:.1f}] mm",
                )
                rows_pass2 = generate_serpentine_rows(
                    x_lo=h_x_lo,
                    x_hi=h_x_hi,
                    y_lo=h_y_lo,
                    y_hi=h_y_hi,
                    step=fine_step,
                    x_min=x_min,
                    x_max=x_max,
                    y_min=y_min,
                    y_max=y_max,
                    anchor_x=hx,
                    anchor_y=hy,
                    outward_dx=out_dx,
                    outward_dy=out_dy,
                    half_shift=True,
                )
                ok_p2 = self._run_serpentine_scan(
                    rows=rows_pass2,
                    visited_all=visited_all,
                    min_sep=max(0.9, fine_step * 0.40),
                    pass_label="加密蛇形",
                    feed=feed,
                    wait_sec=wait_sec,
                    probe_sec=probe_sec,
                    allow_row_trim=False,
                    allow_silent_extend=True,
                )
                if ok_p2 or self._is_aborted():
                    return

                # 3.3 最终兜底：回到静止最强点做最后复核
                if self.best_point and not self._is_aborted():
                    bx, by, bp = self.best_point
                    self.add_log(
                        "info",
                        f"两趟蛇形扫描完毕，返回最高耦合点 ({bx:.1f}, {by:.1f}) [峰值 {bp:.2f}W] 进行最终复核...",
                    )
                    self.state = "FINE_SPIRAL"
                    self.grbl.move_to(bx, by, feed=feed, wait_idle=True, interrupt_cb=self._is_aborted)
                    if not self._is_aborted():
                        ok_final, _, _ = self._wait_for_power_ramp(
                            "最终最强点复核", wait_sec, allow_early_drop_exit=False
                        )
                        if ok_final:
                            return

            # 4. 兜底结束处理
            if not self._is_aborted():
                self.running = False
                self.state = "FAILED"
                if self.best_point and self.best_point[2] > p_detect:
                    bx, by, bp = self.best_point
                    self.state_detail = (
                        f"搜索完成，未稳定达到 ≥{p_charge:.1f}W；已停在静止最强点 "
                        f"({bx:.1f}, {by:.1f})，峰值 {bp:.2f}W（请检查手机电量或线圈与桌面距离）"
                    )
                else:
                    self.state_detail = f"已扫完全部安全区域，未检测到 >{p_detect:.1f}W 的手机信号"
                self.add_log("warn", self.state_detail)

        except Exception as e:
            self.running = False
            self.state = "FAILED"
            self.state_detail = f"运行异常：{e}"
            self.add_log("error", f"自动对准任务异常中止: {e}")

    # ------------------------------------------------------------
    # 导出给前端 GUI 的全量实时状态 & CSV 导出
    # ------------------------------------------------------------

    def get_full_state(self, chart_window_sec: float = 60.0) -> Dict[str, Any]:
        p_snap = self.power.get_snapshot()
        with self._lock:
            trail = list(self.visited_trail)[-500:]
            logs_list = list(self.logs)[-100:]
            cfg = dict(self.config)
            coarse_preview = self.planned_coarse_path
            fine_preview = self.planned_fine_path

        return {
            "state": self.state,
            "state_detail": self.state_detail,
            "running": self.running,
            "elapsed_sec": self.elapsed_sec,
            "wait_remaining_sec": self.wait_remaining_sec,
            "wait_total_sec": self.wait_total_sec,
            "grbl": {
                "connected": self.grbl.connected,
                "port": self.grbl.port_name,
                "machine_state": self.grbl.machine_state,
                "x": round(self.grbl.x, 2),
                "y": round(self.grbl.y, 2),
                "banner": self.grbl.grbl_banner,
            },
            "power": p_snap,
            "chart": self.power.get_chart_series(window_sec=chart_window_sec),
            "config": cfg,
            "map": {
                "coarse_path": coarse_preview,
                "fine_path": fine_preview,
                "trail": trail,
                "hit_point": self.hit_point,
                "best_point": self.best_point,
                "charge_point": self.final_charge_point,
            },
            "logs": logs_list,
        }

    def export_csv(self) -> str:
        buf = io.StringIO()
        writer = csv.DictWriter(
            buf,
            fieldnames=["time", "elapsed_s", "state", "x_mm", "y_mm", "power_w", "voltage_v", "current_ma"],
        )
        writer.writeheader()
        with self._lock:
            for row in self.experiment_rows:
                writer.writerow(row)
        return buf.getvalue()
