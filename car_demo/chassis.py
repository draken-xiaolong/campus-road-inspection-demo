"""底盘：前进 / 后退 / 左转 / 右转。

底盘驱动板走 UART（USB 转 TTL），115200 8N1。每 50 ms 发一帧 8 字节指令（小端）：

    uint16 0xABCD | int16 steer | int16 speed | uint16 校验（前三个字段按 uint16 异或）

speed / steer 是 RPM 量级：speed = (左轮 + 右轮) / 2，steer = 左轮 - 右轮。
驱动板本身没有超时保护，所以这里做了“死人开关”：网页 0.4 秒没续命就自动发零速度。
"""
from __future__ import annotations

import struct
import threading
import time
from typing import Any, Dict, Optional

START = 0xABCD
CMD_FMT = "<HhhH"
SEND_PERIOD = 0.05     # 20 Hz
DEADMAN_SEC = 0.4


def make_command(steer: int, speed: int) -> bytes:
    """打包一帧底盘指令。"""
    steer = max(-1000, min(1000, int(steer)))
    speed = max(-1000, min(1000, int(speed)))
    chk = (START ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)) & 0xFFFF
    return struct.pack(CMD_FMT, START, steer, speed, chk)


class MockPort:
    """没有硬件时用：只记录最后收到的指令。"""

    def __init__(self) -> None:
        self.last = (0, 0)

    def write(self, data: bytes) -> int:
        if len(data) == 8:
            start, steer, speed, chk = struct.unpack(CMD_FMT, data)
            if start == START and chk == (START ^ (steer & 0xFFFF) ^ (speed & 0xFFFF)) & 0xFFFF:
                self.last = (steer, speed)
        return len(data)

    def close(self) -> None:
        pass


class Chassis:
    def __init__(self, port: str, max_rpm: int = 30, mock: bool = False) -> None:
        self.port_name = port
        self.max_rpm = max(1, int(max_rpm))
        self.mock = mock
        self.port = None
        self._cmd = {"steer": 0, "speed": 0, "until": 0.0}
        self._sent = {"steer": 0, "speed": 0}
        self._lock = threading.Lock()
        self._run = False
        self.error = ""

    def open(self) -> None:
        if self.mock:
            self.port = MockPort()
        else:
            import serial  # pyserial
            self.port = serial.Serial(self.port_name, 115200, timeout=0)
        self._run = True
        threading.Thread(target=self._loop, daemon=True).start()

    def drive(self, fwd: float, turn: float) -> Dict[str, Any]:
        """fwd：前进为正；turn：左转为正。单位 RPM，会限制在 ±max_rpm。网页按住按钮时每 0.15 秒调一次。"""
        cap = self.max_rpm
        fwd = max(-cap, min(cap, float(fwd)))
        turn = max(-cap, min(cap, float(turn)))
        speed = int(round(fwd))
        steer = int(round(-turn))          # 左转 → 左轮比右轮慢 → steer 为负
        self._cmd.update(steer=steer, speed=speed, until=time.monotonic() + DEADMAN_SEC)
        return {"ok": True, "speed": speed, "steer": steer}

    def stop(self) -> Dict[str, Any]:
        self._cmd.update(steer=0, speed=0, until=0.0)
        with self._lock:
            if self.port:
                for _ in range(3):
                    self.port.write(make_command(0, 0))
        return {"ok": True}

    def _loop(self) -> None:
        while self._run:
            t0 = time.monotonic()
            c = self._cmd
            steer, speed = (c["steer"], c["speed"]) if t0 < c["until"] else (0, 0)
            self._sent = {"steer": steer, "speed": speed}
            with self._lock:
                try:
                    self.port.write(make_command(steer, speed))
                    self.error = ""
                except Exception as exc:  # noqa: BLE001
                    self.error = f"串口写入失败：{exc}"
            time.sleep(max(0.0, SEND_PERIOD - (time.monotonic() - t0)))

    def state(self) -> Dict[str, Any]:
        return {"port": self.port_name, "mock": self.mock, "max_rpm": self.max_rpm, "sent": self._sent,
                "driving": time.monotonic() < self._cmd["until"], "error": self.error}

    def close(self) -> None:
        self.stop()
        self._run = False
        if self.port:
            self.port.close()
