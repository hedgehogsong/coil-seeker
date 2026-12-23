# -*- coding: utf-8 -*-
"""
GRBL 串口通信封装模块（零第三方依赖）
- 优先使用 pyserial（若已安装）
- 未安装 pyserial 时自动使用 Windows 原生 kernel32.dll (ctypes) 驱动串口
- 内置完整软限位拦截、实时坐标查询 (?)、毫秒级急停 (!)、恢复 (~)
- 内置 MockGrblClient 仿真器，方便离线演示与算法验证
"""

from __future__ import annotations

import ctypes
import math
import os
import queue
import re
import threading
import time
from ctypes import wintypes as wt
from typing import Callable, Dict, List, Optional, Tuple

try:
    import serial  # type: ignore
    import serial.tools.list_ports  # type: ignore
    HAS_PYSERIAL = True
except Exception:
    HAS_PYSERIAL = False


# ============================================================
# 1. 列出本机 COM 端口（无需 pyserial）
# ============================================================

def list_serial_ports() -> List[Dict[str, str]]:
    """返回本机可用串口列表: [{'device': 'COM3', 'desc': '...'}, ...]"""
    ports: List[Dict[str, str]] = []
    if HAS_PYSERIAL:
        try:
            for p in serial.tools.list_ports.comports():
                ports.append({"device": p.device, "desc": p.description or p.device})
            if ports:
                ports.sort(key=lambda x: _com_sort_key(x["device"]))
                return ports
        except Exception:
            pass

    if os.name == "nt":
        try:
            import winreg
            key_path = r"HARDWARE\DEVICEMAP\SERIALCOMM"
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path) as key:
                idx = 0
                while True:
                    try:
                        name, val, _ = winreg.EnumValue(key, idx)
                        idx += 1
                        ports.append({"device": str(val), "desc": f"{val} ({name})"})
                    except OSError:
                        break
        except Exception:
            pass

    ports.sort(key=lambda x: _com_sort_key(x["device"]))
    return ports


def _com_sort_key(dev: str) -> Tuple[int, str]:
    m = re.search(r"(\d+)$", dev)
    return (int(m.group(1)) if m else 9999, dev)


# ============================================================
# 2. 纯 Python 标准库 Windows Win32 原生串口驱动 (ctypes)
# ============================================================

if os.name == "nt":
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)

    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    OPEN_EXISTING = 3
    FILE_ATTRIBUTE_NORMAL = 0x80
    INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
    PURGE_RXABORT = 0x0002
    PURGE_RXCLEAR = 0x0008
    PURGE_TXABORT = 0x0001
    PURGE_TXCLEAR = 0x0004
    SETDTR = 5
    CLRDTR = 6

    class DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wt.DWORD),
            ("BaudRate", wt.DWORD),
            ("fBinary", wt.DWORD, 1),
            ("fParity", wt.DWORD, 1),
            ("fOutxCtsFlow", wt.DWORD, 1),
            ("fOutxDsrFlow", wt.DWORD, 1),
            ("fDtrControl", wt.DWORD, 2),
            ("fDsrSensitivity", wt.DWORD, 1),
            ("fTXContinueOnXoff", wt.DWORD, 1),
            ("fOutX", wt.DWORD, 1),
            ("fInX", wt.DWORD, 1),
            ("fErrorChar", wt.DWORD, 1),
            ("fNull", wt.DWORD, 1),
            ("fRtsControl", wt.DWORD, 2),
            ("fAbortOnError", wt.DWORD, 1),
            ("fDummy2", wt.DWORD, 17),
            ("wReserved", wt.WORD),
            ("XonLim", wt.WORD),
            ("XoffLim", wt.WORD),
            ("ByteSize", wt.BYTE),
            ("Parity", wt.BYTE),
            ("StopBits", wt.BYTE),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", wt.WORD),
        ]

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", wt.DWORD),
            ("ReadTotalTimeoutMultiplier", wt.DWORD),
            ("ReadTotalTimeoutConstant", wt.DWORD),
            ("WriteTotalTimeoutMultiplier", wt.DWORD),
            ("WriteTotalTimeoutConstant", wt.DWORD),
        ]

    class COMSTAT(ctypes.Structure):
        _fields_ = [
            ("fCtsHold", wt.DWORD, 1),
            ("fDsrHold", wt.DWORD, 1),
            ("fRlsdHold", wt.DWORD, 1),
            ("fXoffHold", wt.DWORD, 1),
            ("fXoffSent", wt.DWORD, 1),
            ("fEof", wt.DWORD, 1),
            ("fTxim", wt.DWORD, 1),
            ("fReserved", wt.DWORD, 25),
            ("cbInQue", wt.DWORD),
            ("cbOutQue", wt.DWORD),
        ]

    kernel32.CreateFileW.argtypes = [
        wt.LPCWSTR, wt.DWORD, wt.DWORD, ctypes.c_void_p,
        wt.DWORD, wt.DWORD, wt.HANDLE,
    ]
    kernel32.CreateFileW.restype = wt.HANDLE
    kernel32.CloseHandle.argtypes = [wt.HANDLE]
    kernel32.CloseHandle.restype = wt.BOOL
    kernel32.GetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(DCB)]
    kernel32.GetCommState.restype = wt.BOOL
    kernel32.SetCommState.argtypes = [wt.HANDLE, ctypes.POINTER(DCB)]
    kernel32.SetCommState.restype = wt.BOOL
    kernel32.SetCommTimeouts.argtypes = [wt.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
    kernel32.SetCommTimeouts.restype = wt.BOOL
    kernel32.SetupComm.argtypes = [wt.HANDLE, wt.DWORD, wt.DWORD]
    kernel32.SetupComm.restype = wt.BOOL
    kernel32.PurgeComm.argtypes = [wt.HANDLE, wt.DWORD]
    kernel32.PurgeComm.restype = wt.BOOL
    kernel32.ClearCommError.argtypes = [wt.HANDLE, ctypes.POINTER(wt.DWORD), ctypes.POINTER(COMSTAT)]
    kernel32.ClearCommError.restype = wt.BOOL
    kernel32.EscapeCommFunction.argtypes = [wt.HANDLE, wt.DWORD]
    kernel32.EscapeCommFunction.restype = wt.BOOL
    kernel32.ReadFile.argtypes = [
        wt.HANDLE, ctypes.c_void_p, wt.DWORD, ctypes.POINTER(wt.DWORD), ctypes.c_void_p,
    ]
    kernel32.ReadFile.restype = wt.BOOL
    kernel32.WriteFile.argtypes = [
        wt.HANDLE, ctypes.c_void_p, wt.DWORD, ctypes.POINTER(wt.DWORD), ctypes.c_void_p,
    ]
    kernel32.WriteFile.restype = wt.BOOL


class Win32SerialPort:
    """基于 kernel32.dll 的轻量级非阻塞 Windows 串口实现。"""

    def __init__(self, port: str, baudrate: int = 115200):
        self.port = port
        self.baudrate = baudrate
        self.handle: Optional[int] = None
        self._open()

    def _open(self) -> None:
        dev_name = f"\\\\.\\{self.port}" if not self.port.startswith("\\\\.\\") else self.port
        h = kernel32.CreateFileW(
            dev_name,
            GENERIC_READ | GENERIC_WRITE,
            0,
            None,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            None,
        )
        if h is None or h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            if err == 5:
                raise RuntimeError(f"串口 {self.port} 已被其他程序占用（请先关闭 GrblController.exe）！")
            elif err == 2:
                raise RuntimeError(f"找不到串口 {self.port}（请检查 USB 线是否插好）！")
            raise RuntimeError(f"无法打开串口 {self.port}，Windows 错误码: {err}")

        self.handle = h
        try:
            kernel32.SetupComm(h, 4096, 4096)

            dcb = DCB()
            dcb.DCBlength = ctypes.sizeof(DCB)
            if not kernel32.GetCommState(h, ctypes.byref(dcb)):
                raise RuntimeError(f"GetCommState 失败: {ctypes.get_last_error()}")

            dcb.BaudRate = int(self.baudrate)
            dcb.ByteSize = 8
            dcb.Parity = 0       # NOPARITY
            dcb.StopBits = 0     # ONESTOPBIT
            dcb.fBinary = 1
            dcb.fParity = 0
            dcb.fOutxCtsFlow = 0
            dcb.fOutxDsrFlow = 0
            dcb.fOutX = 0
            dcb.fInX = 0
            dcb.fNull = 0
            dcb.fAbortOnError = 0
            dcb.fDtrControl = 1  # DTR_CONTROL_ENABLE
            dcb.fRtsControl = 1  # RTS_CONTROL_ENABLE

            if not kernel32.SetCommState(h, ctypes.byref(dcb)):
                raise RuntimeError(f"SetCommState 失败: {ctypes.get_last_error()}")

            timeouts = COMMTIMEOUTS()
            timeouts.ReadIntervalTimeout = 0xFFFFFFFF  # MAXDWORD -> 立即返回缓冲数据
            timeouts.ReadTotalTimeoutMultiplier = 0
            timeouts.ReadTotalTimeoutConstant = 0
            timeouts.WriteTotalTimeoutMultiplier = 10
            timeouts.WriteTotalTimeoutConstant = 1000
            if not kernel32.SetCommTimeouts(h, ctypes.byref(timeouts)):
                raise RuntimeError(f"SetCommTimeouts 失败: {ctypes.get_last_error()}")

            # 触发 DTR 脉冲，确保 Arduino UNO 干净复位
            kernel32.EscapeCommFunction(h, CLRDTR)
            time.sleep(0.05)
            kernel32.EscapeCommFunction(h, SETDTR)
            kernel32.PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT)
        except Exception:
            self.close()
            raise

    @property
    def is_open(self) -> bool:
        return self.handle is not None

    def read_available(self) -> bytes:
        if self.handle is None:
            return b""
        errors = wt.DWORD(0)
        stat = COMSTAT()
        if not kernel32.ClearCommError(self.handle, ctypes.byref(errors), ctypes.byref(stat)):
            return b""
        avail = int(stat.cbInQue)
        if avail <= 0:
            return b""
        to_read = min(avail, 4096)
        buf = ctypes.create_string_buffer(to_read)
        read_cnt = wt.DWORD(0)
        ok = kernel32.ReadFile(self.handle, buf, to_read, ctypes.byref(read_cnt), None)
        if not ok or read_cnt.value == 0:
            return b""
        return buf.raw[: read_cnt.value]

    def write(self, data: bytes) -> int:
        if self.handle is None:
            raise RuntimeError("串口未打开")
        written = wt.DWORD(0)
        ok = kernel32.WriteFile(self.handle, data, len(data), ctypes.byref(written), None)
        if not ok:
            raise RuntimeError(f"串口写入失败，错误码: {ctypes.get_last_error()}")
        return int(written.value)

    def close(self) -> None:
        if self.handle is not None:
            try:
                kernel32.PurgeComm(self.handle, PURGE_RXCLEAR | PURGE_TXCLEAR)
                kernel32.CloseHandle(self.handle)
            except Exception:
                pass
            self.handle = None


class PySerialAdapter:
    """若系统安装了 pyserial，适配为统一接口。"""

    def __init__(self, port: str, baudrate: int = 115200):
        self._ser = serial.Serial(port=port, baudrate=baudrate, timeout=0, write_timeout=1.0)
        try:
            self._ser.dtr = False
            time.sleep(0.05)
            self._ser.dtr = True
            self._ser.reset_input_buffer()
            self._ser.reset_output_buffer()
        except Exception:
            pass

    @property
    def is_open(self) -> bool:
        return bool(self._ser and self._ser.is_open)

    def read_available(self) -> bytes:
        if not self.is_open:
            return b""
        n = self._ser.in_waiting
        return self._ser.read(n) if n > 0 else b""

    def write(self, data: bytes) -> int:
        if not self.is_open:
            raise RuntimeError("串口未打开")
        return int(self._ser.write(data))

    def close(self) -> None:
        if self._ser:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None


# ============================================================
# 3. GRBL 运动控制器（支持真实串口 + 软限位保护 + 实时坐标）
# ============================================================

STATUS_RE_09 = re.compile(
    r"<([^,|]+).*?(?:MPos:([-\d.]+),([-\d.]+),([-\d.]+))?.*?(?:WPos:([-\d.]+),([-\d.]+),([-\d.]+))?"
)


class GrblClient:
    """直接通过串口与 GRBL 0.9j / 1.1 通信的控制客户端。"""

    def __init__(self, log_cb: Optional[Callable[[str, str], None]] = None):
        self._log_cb = log_cb
        self._port_obj = None
        self._io_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._rx_buf = bytearray()
        self._ok_queue: "queue.Queue[str]" = queue.Queue()
        self._stop_evt = threading.Event()
        self._reader_thread: Optional[threading.Thread] = None

        self.connected = False
        self.port_name = ""
        self.baudrate = 115200
        self.grbl_banner = ""
        self.machine_state = "Disconnected"  # Idle / Run / Hold / Alarm / Disconnected
        self.x = 0.0
        self.y = 0.0
        self.mpos_x = 0.0
        self.mpos_y = 0.0
        self.wco_x = 0.0
        self.wco_y = 0.0
        self.last_status_time = 0.0

        # 绝对安全移动软限位（可随配置更新，底层强拦截）
        self.x_min = -30.0
        self.x_max = 30.0
        self.y_min = -30.0
        self.y_max = 30.0

    def _log(self, level: str, msg: str) -> None:
        if self._log_cb:
            self._log_cb(level, msg)

    def set_bounds(self, x_min: float, x_max: float, y_min: float, y_max: float) -> None:
        self.x_min = float(x_min)
        self.x_max = float(x_max)
        self.y_min = float(y_min)
        self.y_max = float(y_max)

    def connect(self, port: str, baudrate: int = 115200) -> str:
        self.disconnect()
        self._log("info", f"正在打开串口 {port} (波特率 {baudrate})...")
        if HAS_PYSERIAL:
            self._port_obj = PySerialAdapter(port, baudrate)
            backend = "pyserial"
        else:
            self._port_obj = Win32SerialPort(port, baudrate)
            backend = "Win32 原生驱动"

        self.port_name = port
        self.baudrate = baudrate
        self.connected = True
        self.grbl_banner = ""
        self.machine_state = "Connecting"
        self._rx_buf.clear()
        self._drain_ok_queue()

        self._stop_evt.clear()
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()

        # 等待 Arduino UNO 复位并吐出 Grbl 启动欢迎信息
        deadline = time.time() + 2.6
        while time.time() < deadline and not self.grbl_banner:
            time.sleep(0.05)

        # 若未自动吐欢迎词，发一个空回车和 ? 主动探测
        if not self.grbl_banner:
            try:
                self._write_raw(b"\r\n")
                time.sleep(0.2)
                self.query_status(timeout=1.0)
            except Exception:
                pass
        else:
            self.query_status(timeout=1.0)

        # 初始化为绝对坐标模式 + 毫米单位
        try:
            self.send_gcode("G21", timeout=2.0)  # 毫米单位
            self.send_gcode("G90", timeout=2.0)  # 绝对坐标
        except Exception as e:
            self._log("warn", f"初始化 G21/G90 警告: {e}")

        info = self.grbl_banner or f"已连接 ({self.machine_state})"
        self._log("ok", f"串口 {port} 连接成功 [{backend}]：{info}")
        return info

    def disconnect(self) -> None:
        self._stop_evt.set()
        if self._reader_thread and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=0.5)
        self._reader_thread = None
        with self._io_lock:
            if self._port_obj is not None:
                try:
                    self._port_obj.close()
                except Exception:
                    pass
                self._port_obj = None
        self.connected = False
        self.machine_state = "Disconnected"

    def _drain_ok_queue(self) -> None:
        while True:
            try:
                self._ok_queue.get_nowait()
            except queue.Empty:
                break

    def _write_raw(self, data: bytes) -> None:
        with self._io_lock:
            if not self._port_obj or not self._port_obj.is_open:
                raise RuntimeError("串口未连接")
            self._port_obj.write(data)

    def _reader_loop(self) -> None:
        while not self._stop_evt.is_set():
            chunk = b""
            with self._io_lock:
                if self._port_obj and self._port_obj.is_open:
                    try:
                        chunk = self._port_obj.read_available()
                    except Exception:
                        chunk = b""
            if chunk:
                self._rx_buf.extend(chunk)
                while b"\n" in self._rx_buf:
                    idx = self._rx_buf.index(b"\n")
                    raw_line = bytes(self._rx_buf[:idx]).decode("utf-8", errors="ignore").strip()
                    del self._rx_buf[: idx + 1]
                    if raw_line:
                        self._handle_line(raw_line)
            else:
                time.sleep(0.02)

    def _handle_line(self, line: str) -> None:
        if line.startswith("<") and line.endswith(">"):
            self._parse_status(line)
            return
        if "Grbl" in line:
            self.grbl_banner = line
            self._log("grbl", f"← {line}")
            return
        if line == "ok" or line.startswith("error:"):
            self._ok_queue.put(line)
            if line.startswith("error:"):
                self._log("error", f"← {line}")
            return
        if line.startswith("ALARM:"):
            self.machine_state = "Alarm"
            self._log("error", f"← {line}")
            return
        self._log("grbl", f"← {line}")

    def _parse_status(self, line: str) -> None:
        inner = line[1:-1]
        # 兼容 GRBL 0.9j (<Idle,MPos:x,y,z,WPos:x,y,z>) 和 GRBL 1.1 (<Idle|MPos:x,y,z|WCO:x,y,z>)
        state_match = re.match(r"^([^,|]+)", inner)
        if state_match:
            self.machine_state = state_match.group(1).strip()

        m_mpos = re.search(r"MPos:([-\d.]+),([-\d.]+),([-\d.]+)", inner)
        m_wpos = re.search(r"WPos:([-\d.]+),([-\d.]+),([-\d.]+)", inner)
        m_wco = re.search(r"WCO:([-\d.]+),([-\d.]+),([-\d.]+)", inner)

        if m_mpos:
            self.mpos_x = float(m_mpos.group(1))
            self.mpos_y = float(m_mpos.group(2))
        if m_wco:
            self.wco_x = float(m_wco.group(1))
            self.wco_y = float(m_wco.group(2))
        if m_wpos:
            self.x = float(m_wpos.group(1))
            self.y = float(m_wpos.group(2))
        elif m_mpos:
            self.x = self.mpos_x - self.wco_x
            self.y = self.mpos_y - self.wco_y

        self.last_status_time = time.time()

    def send_realtime(self, byte_char: bytes, desc: str = "") -> None:
        """发送 GRBL 单字节实时控制命令 (! 暂停 / ~ 恢复 / ? 查询 / \x18 软复位)。"""
        if not self.connected:
            return
        self._write_raw(byte_char)
        if desc:
            self._log("cmd", f"→ [实时] {desc}")

    def feed_hold(self) -> None:
        """毫秒级减速刹停（不丢失坐标！）。"""
        self.send_realtime(b"!", "Feed Hold 立即刹停 (!)")

    def cycle_resume(self) -> None:
        """解除 Feed Hold 暂停状态。"""
        self.send_realtime(b"~", "Cycle Start 恢复 (~)")

    def soft_reset(self) -> None:
        """发送 Ctrl-X 软复位并重新设置当前已知工作坐标。"""
        self.send_realtime(b"\x18", "软复位 (Ctrl-X)")
        time.sleep(1.0)
        self._drain_ok_queue()
        self.query_status(timeout=1.0)

    def query_status(self, timeout: float = 0.5) -> Tuple[str, float, float]:
        if not self.connected:
            return ("Disconnected", self.x, self.y)
        prev = self.last_status_time
        try:
            self._write_raw(b"?")
        except Exception:
            return (self.machine_state, self.x, self.y)
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self.last_status_time > prev:
                break
            time.sleep(0.02)
        return (self.machine_state, self.x, self.y)

    def send_gcode(self, cmd: str, timeout: float = 5.0, quiet: bool = False) -> str:
        cmd = cmd.strip()
        if not cmd:
            return "ok"
        if not self.connected:
            raise RuntimeError("请先连接 XY 平台串口！")

        with self._cmd_lock:
            self._drain_ok_queue()
            if not quiet:
                self._log("cmd", f"→ {cmd}")
            self._write_raw((cmd + "\n").encode("ascii", errors="ignore"))
            try:
                reply = self._ok_queue.get(timeout=timeout)
                return reply
            except queue.Empty:
                raise TimeoutError(f"发送指令 '{cmd}' 等待 GRBL 应答超时")

    def set_origin_here(self) -> None:
        """将当前物理位置设为工作坐标系原点 (0, 0)。"""
        self.ensure_not_holding()
        self.send_gcode("G92 X0 Y0")
        self.send_gcode("G90")
        self.x = 0.0
        self.y = 0.0
        self.query_status(timeout=0.5)
        self._log("ok", "已将当前位置锁定为工作原点 (0.0, 0.0)")

    def ensure_not_holding(self, timeout: float = 4.0) -> None:
        """如果当前处于 Hold（被 ! 刹停），先发 ~ 走完剩余微步直至 Idle。"""
        st, _, _ = self.query_status(timeout=0.4)
        if st.lower().startswith("hold"):
            self.cycle_resume()
            deadline = time.time() + timeout
            while time.time() < deadline:
                st, _, _ = self.query_status(timeout=0.3)
                if st.lower() == "idle":
                    return
                time.sleep(0.08)

    def move_to(
        self,
        x: float,
        y: float,
        feed: float = 100.0,
        wait_idle: bool = True,
        interrupt_cb: Optional[Callable[[], bool]] = None,
        poll_interval: float = 0.12,
    ) -> str:
        """
        安全直线移动到绝对坐标 (x, y)，带严格边界拦截。
        返回: 'arrived' | 'interrupted' | 'out_of_bounds'
        """
        if not (self.x_min - 1e-6 <= x <= self.x_max + 1e-6 and self.y_min - 1e-6 <= y <= self.y_max + 1e-6):
            self._log(
                "error",
                f"拦截越界移动: 目标 ({x:.2f}, {y:.2f}) 超出安全范围 "
                f"X[{self.x_min}, {self.x_max}] Y[{self.y_min}, {self.y_max}]！",
            )
            return "out_of_bounds"

        # 钳位浮点误差
        tx = max(self.x_min, min(self.x_max, round(x, 2)))
        ty = max(self.y_min, min(self.y_max, round(y, 2)))
        tf = max(10.0, min(3000.0, round(feed, 1)))

        self.ensure_not_holding()
        self.send_gcode(f"G90", quiet=True)
        self.send_gcode(f"G1 X{tx:.2f} Y{ty:.2f} F{tf:.0f}")

        if not wait_idle:
            return "arrived"

        # 计算理论移动时间 + 余量
        dist = math.hypot(tx - self.x, ty - self.y)
        est_sec = (dist / max(tf / 60.0, 0.1)) + 8.0
        deadline = time.time() + max(5.0, est_sec)

        # 给 GRBL 一点时间从 Idle 进入 Run
        time.sleep(0.08)
        while time.time() < deadline:
            if interrupt_cb and interrupt_cb():
                self.feed_hold()
                time.sleep(0.15)
                self.query_status(timeout=0.4)
                return "interrupted"

            st, cx, cy = self.query_status(timeout=0.35)
            if st.lower() == "idle" and math.hypot(cx - tx, cy - ty) < 0.35:
                return "arrived"
            if st.lower() == "alarm":
                self._log("error", "检测到 GRBL 报警 (Alarm)，运动中止！")
                return "interrupted"
            time.sleep(poll_interval)

        # 兜底再查一次
        self.query_status(timeout=0.4)
        return "arrived"


# ============================================================
# 4. 仿真 GRBL 控制器（用于无硬件演示与算法全流程验证）
# ============================================================

class MockGrblClient:
    """高保真虚拟 XY 滑台：按真实 F 速度匀速插补移动，完全模拟 GRBL 行为。"""

    def __init__(self, log_cb: Optional[Callable[[str, str], None]] = None):
        self._log_cb = log_cb
        self.connected = False
        self.port_name = "SIM-COM"
        self.baudrate = 115200
        self.grbl_banner = "Grbl 0.9j [SIMULATION MODE]"
        self.machine_state = "Disconnected"
        self.x = 0.0
        self.y = 0.0
        self.x_min = -30.0
        self.x_max = 30.0
        self.y_min = -30.0
        self.y_max = 30.0
        self._hold = False
        self._speed_multiplier = 1.0  # 仿真倍速（1.0 为真实速度）
        self._lock = threading.Lock()

    def _log(self, level: str, msg: str) -> None:
        if self._log_cb:
            self._log_cb(level, msg)

    def set_bounds(self, x_min: float, x_max: float, y_min: float, y_max: float) -> None:
        self.x_min, self.x_max, self.y_min, self.y_max = x_min, x_max, y_min, y_max

    def connect(self, port: str = "SIM", baudrate: int = 115200) -> str:
        self.connected = True
        self.port_name = "模拟滑台 (SIM)"
        self.machine_state = "Idle"
        self._hold = False
        self._log("ok", "已进入【仿真演示模式】：虚拟 CoreXY 滑台就绪，原点 (0.0, 0.0)")
        return self.grbl_banner

    def disconnect(self) -> None:
        self.connected = False
        self.machine_state = "Disconnected"

    def feed_hold(self) -> None:
        self._hold = True
        self.machine_state = "Hold"
        self._log("cmd", "→ [模拟实时] Feed Hold 立即刹停 (!)")

    def cycle_resume(self) -> None:
        self._hold = False
        self.machine_state = "Idle"
        self._log("cmd", "→ [模拟实时] Cycle Start 恢复 (~)")

    def soft_reset(self) -> None:
        self._hold = False
        self.machine_state = "Idle"
        self._log("cmd", "→ [模拟实时] 软复位 (Ctrl-X)")

    def query_status(self, timeout: float = 0.5) -> Tuple[str, float, float]:
        with self._lock:
            return (self.machine_state, self.x, self.y)

    def send_gcode(self, cmd: str, timeout: float = 5.0, quiet: bool = False) -> str:
        cmd = cmd.strip()
        if not quiet:
            self._log("cmd", f"→ [SIM] {cmd}")
        if cmd.upper().startswith("G92"):
            with self._lock:
                self.x = 0.0
                self.y = 0.0
        elif cmd.upper().startswith(("G0", "G1")):
            mx = re.search(r"X([-\d.]+)", cmd, re.I)
            my = re.search(r"Y([-\d.]+)", cmd, re.I)
            mf = re.search(r"F([-\d.]+)", cmd, re.I)
            tx = float(mx.group(1)) if mx else self.x
            ty = float(my.group(1)) if my else self.y
            tf = float(mf.group(1)) if mf else 100.0
            self.move_to(tx, ty, tf, wait_idle=True)
        return "ok"

    def set_origin_here(self) -> None:
        with self._lock:
            self.x = 0.0
            self.y = 0.0
            self._hold = False
            self.machine_state = "Idle"
        self._log("ok", "[SIM] 已将当前位置设为原点 (0.0, 0.0)")

    def ensure_not_holding(self, timeout: float = 4.0) -> None:
        if self._hold:
            self._hold = False
            self.machine_state = "Idle"

    def move_to(
        self,
        x: float,
        y: float,
        feed: float = 100.0,
        wait_idle: bool = True,
        interrupt_cb: Optional[Callable[[], bool]] = None,
        poll_interval: float = 0.08,
    ) -> str:
        if not (self.x_min - 1e-6 <= x <= self.x_max + 1e-6 and self.y_min - 1e-6 <= y <= self.y_max + 1e-6):
            self._log("error", f"[SIM] 拦截越界坐标 ({x:.2f}, {y:.2f})")
            return "out_of_bounds"

        tx = max(self.x_min, min(self.x_max, round(x, 2)))
        ty = max(self.y_min, min(self.y_max, round(y, 2)))
        tf = max(10.0, min(3000.0, round(feed, 1)))
        self._hold = False
        self._log("cmd", f"→ [SIM] G1 X{tx:.2f} Y{ty:.2f} F{tf:.0f}")

        with self._lock:
            sx, sy = self.x, self.y
            self.machine_state = "Run"

        dist = math.hypot(tx - sx, ty - sy)
        speed_mm_s = (tf / 60.0) * self._speed_multiplier
        total_t = dist / max(speed_mm_s, 0.1)
        t0 = time.time()

        while True:
            if self._hold or (interrupt_cb and interrupt_cb()):
                self._hold = True
                self.machine_state = "Hold"
                return "interrupted"

            elapsed = time.time() - t0
            frac = 1.0 if total_t <= 1e-4 else min(1.0, elapsed / total_t)
            with self._lock:
                self.x = sx + (tx - sx) * frac
                self.y = sy + (ty - sy) * frac

            if frac >= 1.0:
                with self._lock:
                    self.x = tx
                    self.y = ty
                    self.machine_state = "Idle"
                return "arrived"
            time.sleep(min(poll_interval, 0.06))
