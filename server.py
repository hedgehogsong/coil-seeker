# -*- coding: utf-8 -*-
"""
小范围自动对准式无线充电器 —— 本地 Web GUI 服务器（零第三方依赖）
启动后自动用独立桌面应用窗口（Edge/Chrome App 模式）打开可视化控制界面。
"""

from __future__ import annotations

import json
import os
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Dict

# 确保可以导入同目录下的模块
APP_DIR = Path(__file__).resolve().parent
if str(APP_DIR) not in sys.path:
    sys.path.insert(0, str(APP_DIR))

from align_controller import AlignmentSystem
from serial_grbl import list_serial_ports

UI_INDEX_PATH = APP_DIR / "ui" / "index.html"
SYSTEM = AlignmentSystem()


def _find_free_port(preferred: int = 8765) -> int:
    for port in range(preferred, preferred + 30):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _open_gui_window(url: str) -> None:
    """优先使用 Edge / Chrome 的 --app 模式以独立桌面窗口打开，失败则回退默认浏览器。"""
    time.sleep(0.6)
    candidates = [
        shutil.which("msedge"),
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
        shutil.which("chrome"),
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
    ]
    for exe in candidates:
        if exe and os.path.exists(exe):
            try:
                subprocess.Popen(
                    [exe, f"--app={url}", "--window-size=1420,880"],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return
            except Exception:
                pass
    try:
        webbrowser.open(url)
    except Exception:
        pass


class ApiHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, format: str, *args: Any) -> None:
        # 静默常规轮询 HTTP 日志，保持控制台整洁
        return

    def _send_json(self, payload: Dict[str, Any], status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, content: bytes, content_type: str, extra_headers: Dict[str, str] | None = None) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, v)
        self.send_header("Content-Length", str(len(content)))
        self.end_headers()
        self.wfile.write(content)

    def _read_json_body(self) -> Dict[str, Any]:
        length = int(self.headers.get("Content-Length", "0") or "0")
        if length <= 0:
            return {}
        raw = self.rfile.read(length).decode("utf-8", errors="ignore")
        return json.loads(raw) if raw.strip() else {}

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        qs = urllib.parse.parse_qs(parsed.query)

        try:
            if path in ("/", "/index.html"):
                html = UI_INDEX_PATH.read_bytes()
                self._send_bytes(html, "text/html; charset=utf-8")
                return

            if path == "/api/state":
                win = float(qs.get("win", ["60"])[0])
                self._send_json(SYSTEM.get_full_state(chart_window_sec=win))
                return

            if path == "/api/ports":
                self._send_json({"ports": list_serial_ports()})
                return

            if path == "/api/export_csv":
                csv_text = SYSTEM.export_csv().encode("utf-8-sig")
                fname = f"wireless_align_{time.strftime('%Y%m%d_%H%M%S')}.csv"
                self._send_bytes(
                    csv_text,
                    "text/csv; charset=utf-8",
                    {"Content-Disposition": f'attachment; filename="{fname}"'},
                )
                return

            self._send_json({"error": f"Unknown endpoint: {path}"}, status=404)
        except Exception as e:
            self._send_json({"ok": False, "error": str(e)}, status=500)

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        try:
            body = self._read_json_body()

            if path == "/api/connect":
                res = SYSTEM.connect_device(
                    port=body.get("port"),
                    baudrate=body.get("baudrate"),
                    sim_mode=body.get("sim_mode"),
                )
                self._send_json(res)
                return

            if path == "/api/disconnect":
                SYSTEM.disconnect_device()
                self._send_json({"ok": True})
                return

            if path == "/api/config":
                cfg = SYSTEM.update_config(body)
                self._send_json({"ok": True, "config": cfg})
                return

            if path == "/api/start":
                SYSTEM.start_alignment()
                self._send_json({"ok": True})
                return

            if path == "/api/stop":
                SYSTEM.stop_alignment()
                self._send_json({"ok": True})
                return

            if path == "/api/estop":
                SYSTEM.emergency_stop()
                self._send_json({"ok": True})
                return

            if path == "/api/resume":
                SYSTEM.resume_hold()
                self._send_json({"ok": True})
                return

            if path == "/api/set_origin":
                SYSTEM.set_origin_zero()
                self._send_json({"ok": True})
                return

            if path == "/api/go_origin":
                SYSTEM.manual_goto(0.0, 0.0)
                self._send_json({"ok": True})
                return

            if path == "/api/jog":
                dx = float(body.get("dx", 0.0))
                dy = float(body.get("dy", 0.0))
                SYSTEM.manual_jog(dx, dy)
                self._send_json({"ok": True})
                return

            if path == "/api/goto":
                x = float(body["x"])
                y = float(body["y"])
                feed = body.get("feed")
                SYSTEM.manual_goto(x, y, float(feed) if feed is not None else None)
                self._send_json({"ok": True})
                return

            if path == "/api/gcode":
                cmd = str(body.get("cmd", "")).strip()
                reply = SYSTEM.send_raw_gcode(cmd)
                self._send_json({"ok": True, "reply": reply})
                return

            if path == "/api/clear_logs":
                with SYSTEM._lock:
                    SYSTEM.logs.clear()
                self._send_json({"ok": True})
                return

            if path == "/api/clear_chart":
                SYSTEM.power.clear_history()
                self._send_json({"ok": True})
                return

            self._send_json({"ok": False, "error": f"Unknown endpoint: {path}"}, status=404)
        except Exception as e:
            self._send_json({"ok": False, "error": str(e)}, status=400)


def main() -> None:
    no_browser = "--no-browser" in sys.argv
    preferred_port = 8765
    for arg in sys.argv[1:]:
        if arg.startswith("--port="):
            preferred_port = int(arg.split("=", 1)[1])

    port = _find_free_port(preferred_port)
    url = f"http://127.0.0.1:{port}/"
    server = ThreadingHTTPServer(("127.0.0.1", port), ApiHandler)

    print("=" * 62)
    print("  小范围自动对准式无线充电器 · 可视化控制中心")
    print(f"  本地服务地址: {url}")
    print(f"  功率接口地址: {SYSTEM.power.base_url}/api/data (可通过环境变量 POWER_API_URL 配置)")
    print("  提示: 请勿关闭本黑色终端窗口；按 Ctrl+C 可退出服务。")
    print("=" * 62)

    if not no_browser:
        threading.Thread(target=_open_gui_window, args=(url,), daemon=True).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n正在安全停止并释放串口...")
    finally:
        SYSTEM.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
