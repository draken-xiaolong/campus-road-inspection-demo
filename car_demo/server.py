"""小车总控台（开源演示版）：手机或电脑浏览器打开，控制底盘前后左右和相机云台 360° 旋转。

运行：
    python3 -m car_demo.server --mock                     # 没有硬件，模拟运行
    python3 -m car_demo.server --chassis /dev/ttyUSB0 --gimbal /dev/ttyACM0

然后在同一局域网的手机 / 电脑浏览器打开 http://<小车电脑 IP>:8000
只用 Python 标准库 + pyserial。
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .chassis import Chassis
from .gimbal import Gimbal, ServoError

STATIC = Path(__file__).parent / "static"


class App:
    def __init__(self, chassis: Chassis, gimbal: Gimbal, token: str = "") -> None:
        self.chassis = chassis
        self.gimbal = gimbal
        self.token = token

    def handle(self, path: str, body: dict) -> dict:
        c, g = self.chassis, self.gimbal
        if path == "/api/state":
            return {"chassis": c.state(), "gimbal": g.state()}
        if path == "/api/drive":
            return c.drive(body.get("fwd", 0), body.get("turn", 0))
        if path == "/api/stop":                       # 急停：底盘和云台都停
            c.stop()
            g.stop()
            return {"ok": True, "msg": "已停止"}
        if path == "/api/gimbal/goto":
            return g.goto(body.get("pan"), body.get("tilt"))
        if path == "/api/gimbal/nudge":
            return g.nudge(float(body.get("dpan", 0)), float(body.get("dtilt", 0)))
        if path == "/api/gimbal/sweep":
            return g.sweep(int(body.get("speed", 600)))
        if path == "/api/gimbal/home":
            return g.goto(0, 0)
        return {"ok": False, "msg": f"未知接口 {path}"}


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):  # 安静一点
            pass

        def _send(self, code: int, data: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def _json(self, obj: dict, code: int = 200) -> None:
            self._send(code, json.dumps(obj, ensure_ascii=False).encode(), "application/json; charset=utf-8")

        def _authed(self) -> bool:
            return not app.token or self.headers.get("X-Token") == app.token

        def do_GET(self):
            if self.path.startswith("/api/"):
                if not self._authed():
                    return self._json({"ok": False, "msg": "口令不对"}, 401)
                return self._json(app.handle(self.path, {}))
            name = "index.html" if self.path in ("/", "") else self.path.lstrip("/").split("?")[0]
            f = (STATIC / name).resolve()
            if STATIC.resolve() not in f.parents or not f.is_file():
                return self._send(404, b"not found", "text/plain")
            ctype = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css"}.get(
                f.suffix, "application/octet-stream")
            self._send(200, f.read_bytes(), ctype)

        def do_POST(self):
            # 急停不需要口令
            if self.path != "/api/stop" and not self._authed():
                return self._json({"ok": False, "msg": "口令不对"}, 401)
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
                self._json(app.handle(self.path, body))
            except ServoError as exc:
                self._json({"ok": False, "msg": str(exc)}, 500)
            except (ValueError, TypeError) as exc:
                self._json({"ok": False, "msg": f"参数不对：{exc}"}, 400)

    return Handler


def main() -> None:
    ap = argparse.ArgumentParser(description="小车总控台（开源演示版）")
    ap.add_argument("--mock", action="store_true", help="没有硬件，模拟底盘和舵机")
    ap.add_argument("--chassis", default=os.environ.get("CHASSIS_PORT", "/dev/ttyUSB0"), help="底盘串口")
    ap.add_argument("--gimbal", default=os.environ.get("GIMBAL_PORT", "/dev/ttyACM0"), help="舵机驱动板串口")
    ap.add_argument("--max-rpm", type=int, default=int(os.environ.get("MAX_RPM", 30)), help="底盘速度上限（RPM）")
    ap.add_argument("--pan-center", type=int, default=int(os.environ.get("PAN_CENTER", 2048)),
                    help="水平舵机朝正前方时的原始位置（0~4095）")
    ap.add_argument("--tilt-center", type=int, default=int(os.environ.get("TILT_CENTER", 2048)),
                    help="俯仰舵机水平时的原始位置（0~4095）")
    ap.add_argument("--pan-invert", action="store_true", help="水平舵机方向反了就加这个")
    ap.add_argument("--tilt-invert", action="store_true", help="俯仰舵机方向反了就加这个")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args()

    chassis = Chassis(a.chassis, a.max_rpm, mock=a.mock)
    gimbal = Gimbal(a.gimbal, pan_center=a.pan_center, tilt_center=a.tilt_center,
                    pan_invert=a.pan_invert, tilt_invert=a.tilt_invert, mock=a.mock)
    chassis.open()
    gimbal.open()
    app = App(chassis, gimbal, token=os.environ.get("DEMO_TOKEN", ""))
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(app))

    def bye(*_):
        chassis.close()
        gimbal.close()
        sys.exit(0)

    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    print(f"总控台已启动：http://{a.host}:{a.port}  {'（模拟模式）' if a.mock else ''}")
    srv.serve_forever()


if __name__ == "__main__":
    main()
