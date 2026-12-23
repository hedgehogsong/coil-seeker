# -*- coding: utf-8 -*-
"""
实时电功率读取客户端（零第三方依赖）
- 默认读取环境变量 POWER_API_URL（未设置时回退到示例占位地址 https://power-api.example.com）
- 直接轮询 <POWER_API_URL>/api/data?since=<lastT>
- 提供最新功率/电压/电流、抗毛刺平滑值、近 1s 稳定性、上升斜率与历史波形缓冲
- 内置虚拟手机电磁耦合仿真器（带约 20s 渐进功率爬升模型），供离线测试使用
"""

from __future__ import annotations

import collections
import json
import math
import os
import random
import ssl
import threading
import time
import urllib.error
import urllib.request
from typing import Callable, Deque, Dict, List, Optional, Tuple

DEFAULT_POWER_API_URL = "https://power-api.example.com"


def get_default_power_url() -> str:
    """优先从环境变量 POWER_API_URL 获取功率测试接口地址，否则回退到示例占位地址。"""
    raw = os.environ.get("POWER_API_URL", "").strip()
    clean = (raw or DEFAULT_POWER_API_URL).rstrip("/")
    if clean.endswith("/api/data"):
        clean = clean[: -len("/api/data")]
    return clean or DEFAULT_POWER_API_URL


class PowerMonitor:
    """后台实时拉取网页端电功率数据的客户端。"""

    def __init__(
        self,
        base_url: Optional[str] = None,
        poll_interval: float = 0.45,
        log_cb: Optional[Callable[[str, str], None]] = None,
    ):
        raw_url = base_url if base_url is not None else get_default_power_url()
        clean_url = raw_url.strip().rstrip("/")
        if clean_url.endswith("/api/data"):
            clean_url = clean_url[: -len("/api/data")]
        self.base_url = clean_url or DEFAULT_POWER_API_URL
        self.poll_interval = poll_interval
        self._log_cb = log_cb

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self.samples: Deque[Dict[str, float]] = collections.deque(maxlen=4000)
        self.last_t: float = 0.0
        self.age_sec: Optional[float] = None
        self.online: bool = False
        self.data_live: bool = False
        self.last_error: str = ""
        self.current_p: float = 0.0
        self.current_v: float = 0.0
        self.current_i: float = 0.0
        self.last_fetch_local: float = 0.0

        # 仿真模式相关参数（仅 sim_mode=True 时生效）
        self.sim_mode: bool = False
        self.sim_phone_x: float = 14.0
        self.sim_phone_y: float = -10.0
        self.sim_ramp_tau: float = 7.0  # 一阶惯性时间常数 (~20s 达到 8W+)
        self.sim_sweet_radius: float = 4.2  # 真实充电甜蜜区半径 (mm)，测试脚本可调小至 1.8mm 压测
        self.sim_lockout_enabled: bool = False  # 压测开关：模拟连续偏心失败后的 Qi 保护静默锁定
        self.sim_false_peak: Optional[Tuple[float, float]] = None  # 压测开关：模拟测试4中距真中心12mm的假10W单峰陷阱
        self.sim_pos_getter: Optional[Callable[[], Tuple[float, float]]] = None
        self._sim_p_state: float = 0.07
        self._sim_last_t: float = time.time()
        self._sim_fail_strikes: int = 0
        self._sim_locked_until: float = 0.0
        self._sim_sweet_dwell: float = 0.0
        self._sim_last_pulse_t: float = 0.0

        # SSL 上下文（避免部分校园网/旧证书环境异常）
        self._ssl_ctx = ssl.create_default_context()

    def _log(self, level: str, msg: str) -> None:
        if self._log_cb:
            self._log_cb(level, msg)

    def set_base_url(self, url: str) -> None:
        clean = url.strip().rstrip("/")
        if clean.endswith("/api/data"):
            clean = clean[: -len("/api/data")]
        if clean and clean != self.base_url:
            with self._lock:
                self.base_url = clean
                self.last_t = 0.0
                self.samples.clear()
            self._log("info", f"功率数据源已更新为: {self.base_url}/api/data")

    def set_sim_mode(
        self,
        enabled: bool,
        phone_x: float = 14.0,
        phone_y: float = -10.0,
        pos_getter: Optional[Callable[[], Tuple[float, float]]] = None,
        ramp_sec: float = 20.0,
    ) -> None:
        with self._lock:
            self.sim_mode = enabled
            self.sim_phone_x = float(phone_x)
            self.sim_phone_y = float(phone_y)
            self.sim_pos_getter = pos_getter
            # 约 ramp_sec 秒从 1W 渐进爬升至 8.5W
            self.sim_ramp_tau = max(1.0, ramp_sec / 2.6)
            self.samples.clear()
            self.last_t = 0.0
            self._sim_p_state = 0.07
            self._sim_last_t = time.time()
            self._sim_fail_strikes = 0
            self._sim_locked_until = 0.0
            self._sim_sweet_dwell = 0.0
            self._sim_last_pulse_t = 0.0

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._thread = None

    def clear_history(self) -> None:
        with self._lock:
            self.samples.clear()

    def _run_loop(self) -> None:
        while not self._stop_evt.is_set():
            if self.sim_mode:
                self._step_simulation()
                time.sleep(0.2)
            else:
                self._fetch_once()
                time.sleep(self.poll_interval)

    def _fetch_once(self) -> None:
        with self._lock:
            since = self.last_t
            url = f"{self.base_url}/api/data?since={since}"

        try:
            req = urllib.request.Request(
                url,
                headers={
                    "Cache-Control": "no-cache",
                    "User-Agent": "AutoAlignWirelessCharger/1.0",
                },
            )
            with urllib.request.urlopen(req, timeout=4.0, context=self._ssl_ctx) as resp:
                raw = resp.read().decode("utf-8", errors="ignore")
            data = json.loads(raw)

            samples_in = data.get("samples") or []
            age_sec = data.get("ageSec")

            with self._lock:
                self.online = True
                self.last_error = ""
                self.age_sec = float(age_sec) if age_sec is not None else None
                self.data_live = self.age_sec is not None and self.age_sec < 6.0
                self.last_fetch_local = time.time()

                # 首次拉取时若历史样本非常多，只保留最近 600 个点（约 75 秒）避免卡顿
                if since == 0.0 and len(samples_in) > 600:
                    samples_in = samples_in[-600:]

                # 严格按传感器时间戳去重，避免边界浮点相等重复入队
                new_samples = []
                for s in samples_in:
                    t_val = float(s.get("t", 0.0))
                    if since > 0.0 and t_val <= self.last_t:
                        continue
                    new_samples.append(s)

                if new_samples:
                    now_local = time.time()
                    batch_latest_t = max(float(s.get("t", now_local)) for s in new_samples)
                    # 按单批样本各自的相对时间反推真实本地采样时刻 cap_t，彻底避免把整批 1.5s 历史都压到同一时刻
                    est_age = max(0.15, min(3.0, float(age_sec))) if age_sec is not None else 1.2
                    est_latest_local = now_local - est_age

                    for s in new_samples:
                        t_val = float(s.get("t", now_local))
                        p_val = float(s.get("p", 0.0))
                        v_val = float(s.get("v", 0.0))
                        i_val = float(s.get("i", 0.0))
                        if t_val > self.last_t:
                            self.last_t = t_val
                        cap_t = est_latest_local - max(0.0, batch_latest_t - t_val)
                        self.samples.append({
                            "t": t_val,
                            "local_t": now_local,
                            "cap_t": cap_t,
                            "p": p_val,
                            "v": v_val,
                            "i": i_val,
                        })
                        self.current_p = p_val
                        self.current_v = v_val
                        self.current_i = i_val

        except Exception as e:
            with self._lock:
                self.online = False
                self.data_live = False
                self.last_error = str(e)

    def _step_simulation(self) -> None:
        now = time.time()
        dt = max(0.05, min(1.0, now - self._sim_last_t))
        self._sim_last_t = now

        cx, cy = (0.0, 0.0)
        if self.sim_pos_getter:
            try:
                cx, cy = self.sim_pos_getter()
            except Exception:
                pass

        # 高保真真实物理模型（完全拟合实测 CSV + 两次手动充电高原曲线）：
        # - r <= sim_sweet_radius（甜蜜中心区）：先出现 ~2.5s 的 0.55~0.70W 低高原，随后渐进爬升至 8.5~9.4W 锯齿稳态充电！
        # - sim_sweet_radius < r <= 12.5mm（偏心保护区）：每 ~6.5s 发出一次 1.5~7.5W 尖峰脉冲后立刻跌回 0.066W！
        # - r > 12.5mm（外围冷区）：每 1.2s 发出一次 0.26~0.90W 规律 Ping（撤出至此会立即清除 Qi 静默锁定）！
        r = math.hypot(cx - self.sim_phone_x, cy - self.sim_phone_y)
        r_false = (
            math.hypot(cx - self.sim_false_peak[0], cy - self.sim_false_peak[1])
            if self.sim_false_peak is not None
            else 999.0
        )
        speed_scale = max(1.0, (20.0 / 2.6) / max(self.sim_ramp_tau, 0.5))

        if r > 12.5 and r_false > 11.0:
            # 撤出至外围冷区：立即清除 Qi FOD/保护锁定，恢复 1.2s 规律低功率 Ping
            self._sim_fail_strikes = 0
            self._sim_locked_until = 0.0
            self._sim_sweet_dwell = 0.0
            self._sim_p_state = 0.066
            ping_period = max(0.35, 1.2 / min(speed_scale, 3.0))
            if now - self._sim_last_pulse_t >= ping_period:
                self._sim_last_pulse_t = now
                r_eff = min(r - 12.5, r_false - 11.0)
                p_meas = max(0.26, 0.92 * math.exp(-(max(0.0, r_eff) / 6.0) ** 2))
            else:
                p_meas = 0.066
        elif self.sim_lockout_enabled and now < self._sim_locked_until:
            # 处于 Qi FOD/保护静默锁定期：即使已经移到正中心，仍保持纯平 0.066W（复现测试3的 Y=12.6 38秒静默！）
            self._sim_sweet_dwell = 0.0
            self._sim_p_state = 0.066
            p_meas = 0.066
        elif r <= self.sim_sweet_radius:
            # 真正对准区：先经历 0.55~0.70W 高原平台，再连续平滑攀升至 8.5~9.2W 稳态
            self._sim_fail_strikes = 0
            self._sim_sweet_dwell += dt * speed_scale
            base_target = 9.0 - 0.35 * r
            if self._sim_sweet_dwell < 3.0:
                # 实测图2特征：0.55~0.70W 扁平高原，中间偶发 1 个单采样跌落
                self._sim_p_state = 0.62
                p_meas = 0.62 + random.uniform(-0.04, 0.04)
            else:
                if self._sim_p_state < 1.2:
                    self._sim_p_state = 1.6
                alpha = 1.0 - math.exp(-dt / self.sim_ramp_tau)
                self._sim_p_state += (base_target - self._sim_p_state) * alpha
                ripple = 0.35 * math.sin(now * 6.5) if self._sim_p_state > 5.0 else random.uniform(-0.12, 0.12)
                p_meas = max(0.50, self._sim_p_state + ripple)
        else:
            # 偏心区或假高峰区（如测试4 (-8,-8) 的 10W 金属/边沿 FOD 单峰）：周期性尖峰后立刻跌回 0.066W
            self._sim_sweet_dwell = 0.0
            self._sim_p_state = max(0.066, self._sim_p_state * math.exp(-dt / 0.25))
            amp_phone = 7.6 * math.exp(-((max(0.0, r - self.sim_sweet_radius)) / 5.5) ** 2) if r <= 12.5 else 0.0
            amp_false = 10.2 * math.exp(-((r_false) / 5.2) ** 2) if r_false <= 11.0 else 0.0
            pulse_amp = max(1.3, amp_phone, amp_false)
            cycle_sec = max(1.0, 6.8 / speed_scale)
            if now - self._sim_last_pulse_t >= cycle_sec:
                self._sim_last_pulse_t = now
                p_meas = pulse_amp
                if self.sim_lockout_enabled and pulse_amp >= 3.0:
                    self._sim_fail_strikes += 1
                    if self._sim_fail_strikes >= 3:
                        self._sim_locked_until = now + (28.0 / speed_scale)
                        self._sim_fail_strikes = 0
            else:
                p_meas = 0.066

        noise = random.uniform(-0.03, 0.03) if p_meas > 0.5 else random.uniform(-0.004, 0.004)
        p_meas = max(0.0, p_meas + noise)
        v_meas = 9.13 - 0.045 * p_meas + random.uniform(-0.008, 0.008)
        i_meas = (p_meas / max(v_meas, 1.0)) * 1000.0

        with self._lock:
            self.online = True
            self.data_live = True
            self.age_sec = 0.05
            self.last_error = ""
            self.last_fetch_local = now
            self.current_p = p_meas
            self.current_v = v_meas
            self.current_i = i_meas
            self.samples.append({
                "t": now,
                "local_t": now,
                "cap_t": now,
                "p": round(p_meas, 3),
                "v": round(v_meas, 3),
                "i": round(i_meas, 1),
            })

    # ------------------------------------------------------------
    # 供状态机调用的功率分析接口
    # ------------------------------------------------------------

    def get_snapshot(self) -> Dict:
        with self._lock:
            now = time.time()
            recent = list(self.samples)[-8:]
            p_vals = [s["p"] for s in recent]
            p_smooth = sum(p_vals[-3:]) / len(p_vals[-3:]) if p_vals else 0.0
            win_15 = [s["p"] for s in self.samples if s.get("local_t", 0.0) >= now - 1.5]
            p_peak_15 = max(win_15) if win_15 else self.current_p
            nz_sec = self._calc_continuous_nonzero_locked(baseline_thresh=0.35, since_local_t=0.0)
            plat = self._detect_plateau_locked(since_cap_t=now - 10.0, baseline_thresh=0.35)
            return {
                "online": self.online,
                "data_live": self.data_live,
                "age_sec": self.age_sec,
                "last_error": self.last_error,
                "p": round(self.current_p, 3),
                "p_smooth": round(p_smooth, 3),
                "p_peak_recent": round(p_peak_15, 3),
                "nonzero_sec": round(max(nz_sec, plat["cur_dur"] if plat["active"] else 0.0), 1),
                "plateau_active": bool(plat["is_plateau"] and plat["active"]),
                "v": round(self.current_v, 3),
                "i": round(self.current_i, 1),
                "sim_mode": self.sim_mode,
                "sim_phone": [self.sim_phone_x, self.sim_phone_y],
                "base_url": self.base_url,
            }

    @staticmethod
    def _sample_time(s: Dict[str, float]) -> float:
        return s.get("cap_t", s.get("local_t", 0.0))

    def _calc_continuous_nonzero_locked(
        self,
        baseline_thresh: float = 0.35,
        since_local_t: float = 0.0,
        max_dip_sec: float = 0.40,
    ) -> float:
        """
        内部无锁版本：从最新样本往前倒推，计算功率连续保持 > baseline_thresh 的持续秒数。
        允许高原内部偶发 1~2 采样点（<=0.40s）的短暂毛刺跌落（对齐实测图2 0.55W 高原特征），
        但绝不桥接 1.2s 空载 Ping（间隔 >=1.0s）或 7.2s 单峰脉冲！
        """
        if len(self.samples) < 2:
            return 0.0
        latest = self.samples[-1]
        if self._sample_time(latest) < since_local_t:
            return 0.0
        end_t = latest["t"]
        last_high_t: Optional[float] = None
        start_t: Optional[float] = None
        for s in reversed(self.samples):
            if self._sample_time(s) < since_local_t:
                break
            if s["p"] > baseline_thresh:
                if last_high_t is None:
                    # 允许末尾刚落入 <=0.40s 短暂毛刺
                    if end_t - s["t"] > max_dip_sec:
                        return 0.0
                    last_high_t = s["t"]
                    start_t = s["t"]
                else:
                    if start_t - s["t"] <= max_dip_sec + 0.16:
                        start_t = s["t"]
                    else:
                        break
            else:
                if start_t is not None and (start_t - s["t"]) > max_dip_sec:
                    break
        if last_high_t is None or start_t is None:
            return 0.0
        return max(0.0, last_high_t - start_t)

    def _detect_plateau_locked(
        self,
        since_cap_t: float = 0.0,
        baseline_thresh: float = 0.35,
        max_gap_sec: float = 0.42,
        speed_mult: float = 1.0,
    ) -> Dict[str, float]:
        """
        核心“高原 (Plateau)”检测器 —— 精准区分“充电启动高原 (0.55W~10W)”与“单个山峰脉冲 (1.2s/7.2s)”！
        将间隔 <= max_gap_sec (0.42s) 的 >baseline_thresh 样本合并为一个连续片段（绝不合并 1.2s 周期 Ping）：
        触发高原条件（满足任一）：
          A) 扁平低高原（如实测图2：0.55W 维持 >=1.6s）：
             dur >= min_dur_low 且 有效高样本 >= min_n_low 且 占空比 >= 0.70 且 均值 >= 0.42W；
          B) 上升中高高原（峰值 >= 1.2W）：
             dur >= min_dur_mid 且 有效高样本 >= min_n_mid 且 占空比 >= 0.72 且 均值 >= 0.65W；
          C) 强功率持续高原（峰值 >= 3.0W）：
             dur >= min_dur_hi  且 有效高样本 >= min_n_hi  且 占空比 >= 0.72 且 均值 >= 1.10W。
        """
        win = [s for s in self.samples if self._sample_time(s) >= since_cap_t]
        if len(win) < 3:
            return {
                "is_plateau": 0.0,
                "active": 0.0,
                "best_dur": 0.0,
                "cur_dur": 0.0,
                "best_peak": 0.0,
                "best_avg": 0.0,
                "duty": 0.0,
                "samples": 0.0,
            }

        scale = max(1.0, min(3.0, speed_mult * 0.5)) if self.sim_mode else 1.0
        min_dur_low = max(0.7, 1.6 / scale)
        min_dur_mid = max(0.5, 1.0 / scale)
        min_dur_hi = max(0.4, 0.8 / scale)
        min_n_low = 4 if self.sim_mode else 6
        min_n_mid = 3 if self.sim_mode else 5
        min_n_hi = 3 if self.sim_mode else 4

        # 将相邻间隔 <= max_gap_sec 的高电平点归并为连续片段
        runs: List[Tuple[int, int]] = []  # (start_idx, end_idx) in win
        cur_start: Optional[int] = None
        cur_end: Optional[int] = None
        for idx, s in enumerate(win):
            if s["p"] > baseline_thresh:
                if cur_start is None:
                    cur_start = idx
                    cur_end = idx
                else:
                    gap = s["t"] - win[cur_end]["t"]
                    if gap <= max_gap_sec + 0.16:
                        cur_end = idx
                    else:
                        runs.append((cur_start, cur_end))
                        cur_start = idx
                        cur_end = idx
        if cur_start is not None and cur_end is not None:
            runs.append((cur_start, cur_end))

        latest_t = win[-1]["t"]
        best_is_plat = False
        best_active = False
        best_dur = 0.0
        best_peak = 0.0
        best_avg = 0.0
        best_duty = 0.0
        best_n = 0
        cur_dur = 0.0

        for s_idx, e_idx in runs:
            seg = win[s_idx : e_idx + 1]
            dur = max(0.0, seg[-1]["t"] - seg[0]["t"])
            hi_vals = [x["p"] for x in seg if x["p"] > baseline_thresh]
            n_hi = len(hi_vals)
            duty = n_hi / max(1, len(seg))
            pk = max(hi_vals) if hi_vals else 0.0
            avg_all = sum(x["p"] for x in seg) / max(1, len(seg))
            is_active = (latest_t - seg[-1]["t"]) <= 0.65

            if is_active:
                cur_dur = max(cur_dur, dur)

            cond_a = (dur >= min_dur_low and n_hi >= min_n_low and duty >= 0.70 and avg_all >= 0.42)
            cond_b = (dur >= min_dur_mid and n_hi >= min_n_mid and duty >= 0.72 and pk >= 1.2 and avg_all >= 0.65)
            cond_c = (dur >= min_dur_hi and n_hi >= min_n_hi and duty >= 0.72 and pk >= 3.0 and avg_all >= 1.10)
            is_plat = cond_a or cond_b or cond_c

            # 优先记录触发了高原的片段；若均未触发，则记录最长片段供状态显示
            better = (
                (is_plat and not best_is_plat)
                or (is_plat == best_is_plat and (dur > best_dur + 0.05 or (abs(dur - best_dur) <= 0.05 and pk > best_peak)))
            )
            if better:
                best_is_plat = is_plat
                best_active = is_active
                best_dur = dur
                best_peak = pk
                best_avg = avg_all
                best_duty = duty
                best_n = n_hi

        return {
            "is_plateau": 1.0 if best_is_plat else 0.0,
            "active": 1.0 if best_active else 0.0,
            "best_dur": best_dur,
            "cur_dur": cur_dur,
            "best_peak": best_peak,
            "best_avg": best_avg,
            "duty": best_duty,
            "samples": float(best_n),
        }

    def detect_plateau(
        self,
        since_cap_t: float = 0.0,
        baseline_thresh: float = 0.35,
        speed_mult: float = 1.0,
    ) -> Dict[str, float]:
        """公开线程安全接口：判断自 since_cap_t 以来是否出现充电高原（非单峰脉冲）。"""
        with self._lock:
            return self._detect_plateau_locked(
                since_cap_t=since_cap_t,
                baseline_thresh=baseline_thresh,
                speed_mult=speed_mult,
            )

    def classify_dwell_signal(
        self,
        since_cap_t: float,
        ping_thresh: float = 0.18,
        high_thresh: float = 1.0,
        spike_early_thresh: float = 2.0,
        baseline_thresh: float = 0.35,
    ) -> Dict[str, float]:
        """
        静止驻点信号三分类器（依据测试2+测试3 100%实测规律）：
        - 外围冷区 (is_cold_periodic): 3.2s 内连续出现 >=2 次规律 Ping 且峰值均 < 1.0W；
        - 偏心单峰 (low_since_high_sec): 曾出现 >=2.0W 单峰脉冲后已干净回落至 <=0.35W 基线的时长；
        - 静默锁定 (is_silent): 全程 0 次 >0.18W 脉冲（纯平 0.066W，代表 Qi 处于核心区保护静默！）。
        """
        with self._lock:
            win = [s for s in self.samples if self._sample_time(s) >= since_cap_t]
            if not win:
                return {
                    "sample_count": 0.0,
                    "span_sec": 0.0,
                    "ping_count": 0.0,
                    "max_p": 0.0,
                    "low_since_high_sec": 0.0,
                    "is_cold_periodic": 0.0,
                    "is_silent": 1.0,
                }

            span_sec = max(0.0, win[-1]["t"] - win[0]["t"])
            max_p = max(s["p"] for s in win)

            # 统计独立脉冲次数（相邻高电平间隔 >=0.50s 才算新脉冲）
            ping_count = 0
            last_ping_t: Optional[float] = None
            for s in win:
                if s["p"] > ping_thresh:
                    if last_ping_t is None or (s["t"] - last_ping_t) >= 0.50:
                        ping_count += 1
                    last_ping_t = s["t"]

            # 检查是否出现过 >= spike_early_thresh (2.0W) 的孤立脉冲并已干净跌回基线
            last_hi_idx: Optional[int] = None
            for idx, s in enumerate(win):
                if s["p"] >= spike_early_thresh:
                    last_hi_idx = idx
            low_since_high_sec = 0.0
            if last_hi_idx is not None:
                hi_t = win[last_hi_idx]["t"]
                tail = [x for x in win[last_hi_idx + 1 :] if x["t"] > hi_t + 0.30]
                if tail and all(x["p"] <= baseline_thresh for x in tail):
                    low_since_high_sec = max(0.0, win[-1]["t"] - tail[0]["t"])

            is_cold = (ping_count >= 2 and max_p < high_thresh)
            is_silent = (ping_count == 0 and max_p <= ping_thresh)
            return {
                "sample_count": float(len(win)),
                "span_sec": span_sec,
                "ping_count": float(ping_count),
                "max_p": max_p,
                "low_since_high_sec": low_since_high_sec,
                "is_cold_periodic": 1.0 if is_cold else 0.0,
                "is_silent": 1.0 if is_silent else 0.0,
            }

    def get_continuous_nonzero_sec(self, baseline_thresh: float = 0.35, since_local_t: float = 0.0) -> float:
        """返回当前功率连续不断保持 > baseline_thresh 的秒数。"""
        with self._lock:
            return self._calc_continuous_nonzero_locked(baseline_thresh, since_local_t)

    def get_max_continuous_run_since(self, since_local_t: float, baseline_thresh: float = 0.35) -> Tuple[float, float]:
        """
        扫描自 since_local_t 以来的全部新样本，返回：
        (最长的容错高原持续时长 秒, 该片段内的最高功率 W)。
        """
        with self._lock:
            res = self._detect_plateau_locked(since_cap_t=since_local_t, baseline_thresh=baseline_thresh)
            return (res["best_dur"], res["best_peak"])

    def get_recent_power_stats(self, window_sec: float = 1.5, since_local_t: float = 0.0) -> Dict[str, float]:
        """计算最近 window_sec 秒内（且 cap_t >= since_local_t）的功率统计与上升趋势斜率 (W/s)。"""
        with self._lock:
            if not self.samples:
                return {"latest": 0.0, "avg": 0.0, "min": 0.0, "max": 0.0, "slope": 0.0, "count": 0}
            latest_t = self.samples[-1]["t"]
            win = [
                s for s in self.samples
                if s["t"] >= latest_t - window_sec and self._sample_time(s) >= since_local_t
            ]
            if not win:
                if since_local_t > 0.0:
                    return {"latest": 0.0, "avg": 0.0, "min": 0.0, "max": 0.0, "slope": 0.0, "count": 0}
                win = [self.samples[-1]]
            ps = [s["p"] for s in win]
            slope = 0.0
            if len(win) >= 4:
                dt = win[-1]["t"] - win[0]["t"]
                if dt > 0.3:
                    mid = len(win) // 2
                    p1 = sum(ps[:mid]) / mid
                    p2 = sum(ps[mid:]) / (len(ps) - mid)
                    slope = (p2 - p1) / (dt * 0.5)
            return {
                "latest": ps[-1],
                "avg": sum(ps) / len(ps),
                "min": min(ps),
                "max": max(ps),
                "slope": slope,
                "count": len(ps),
            }

    def get_max_since_local(self, since_local_t: float, max_window_sec: float = 3.0) -> Tuple[float, float]:
        """
        返回自 since_local_t 以来（且不超过最近 max_window_sec 秒）所有接收到的采样点中的
        (最大功率, 对应样本接收的本地时间戳)。
        专门解决 8Hz 批量拉取时，单次 128ms Qi 握手脉冲被埋在批次中间导致漏检的问题！
        """
        with self._lock:
            if not self.samples:
                return (0.0, 0.0)
            cutoff = max(since_local_t, time.time() - max_window_sec)
            best_p = 0.0
            best_lt = 0.0
            for s in reversed(self.samples):
                st_t = self._sample_time(s)
                if st_t < cutoff and s.get("local_t", 0.0) < cutoff:
                    break
                if st_t >= cutoff and s["p"] > best_p:
                    best_p = s["p"]
                    best_lt = st_t
            return (best_p, best_lt)

    def get_max_since_received(self, since_recv_t: float) -> Tuple[float, int]:
        """返回自 since_recv_t 之后通过网络实际新收到的样本最大功率及样本数（供 CSV 避免重复刷写旧尖峰）。"""
        with self._lock:
            best_p = 0.0
            cnt = 0
            for s in reversed(self.samples):
                if s.get("local_t", 0.0) < since_recv_t:
                    break
                cnt += 1
                if s["p"] > best_p:
                    best_p = s["p"]
            return (best_p, cnt)

    def is_power_above(self, threshold: float, min_samples: int = 2) -> bool:
        """持续稳定判定：最近 min_samples 个采样点均超过 threshold（用于确认稳定充电）。"""
        with self._lock:
            if len(self.samples) < min_samples:
                return False
            recent = list(self.samples)[-min_samples:]
            return all(s["p"] > threshold for s in recent)

    def is_power_stable_above(self, threshold: float, hold_sec: float = 2.5, since_local_t: float = 0.0) -> bool:
        """
        确认已进入稳定充电带（适配实测 6.0~7.0W 与 8.0~10.3W 稳态锯齿波）：
        1) 最近 hold_sec 秒内至少有 3 个有效采样点且跨度 >= hold_sec*0.55；
        2) 全程非零且最低谷不低于 threshold - 0.8W（兼容 ±0.5W 正常充电锯齿波动）；
        3) 窗口内平均功率 >= threshold！
        """
        with self._lock:
            if len(self.samples) < 3:
                return False
            eff_hold = max(1.0, float(hold_sec))
            latest_t = self.samples[-1]["t"]
            win = [
                s for s in self.samples
                if s["t"] >= latest_t - eff_hold and self._sample_time(s) >= since_local_t
            ]
            if len(win) < 3:
                return False
            span = win[-1]["t"] - win[0]["t"]
            if span < eff_hold * 0.55:
                return False
            ps = [s["p"] for s in win]
            avg_p = sum(ps) / len(ps)
            floor_p = max(0.5, threshold - 0.8)
            return min(ps) >= floor_p and avg_p >= threshold

    def get_chart_series(self, window_sec: float = 60.0) -> List[Dict[str, float]]:
        with self._lock:
            if not self.samples:
                return []
            latest_t = self.samples[-1]["t"]
            t0 = latest_t - window_sec
            out = [
                {"dt": round(s["t"] - latest_t, 2), "p": round(s["p"], 3)}
                for s in self.samples
                if s["t"] >= t0
            ]
            # 抽稀至最多 300 点，保持前端 60fps 丝滑
            if len(out) > 300:
                step = len(out) / 300.0
                out = [out[int(i * step)] for i in range(300)]
            return out
