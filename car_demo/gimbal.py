"""相机云台：两个飞特 ST3215 总线舵机，ID 1 水平（360° 旋转），ID 2 俯仰。

舵机经 USB 总线舵机驱动板（如微雪 Bus Servo Adapter）接电脑，1 Mbps。
飞特 SCS/STS 串行总线协议：

    发：FF FF ID LEN INSTR 参数… CHK      CHK = ~(ID + LEN + INSTR + 参数和) & 0xFF
    收：FF FF ID LEN ERR   参数… CHK

位置 0~4095 对应一整圈 360°，2048 是中位。多字节数值小端。
出厂 ID 都是 1：两个舵机要先单独接上，把俯仰舵机改成 ID 2（见 tools/set_id.py）。
"""
from __future__ import annotations

import threading
import time
from typing import Any, Dict, Optional, Tuple

PING, READ, WRITE = 0x01, 0x02, 0x03
REG_ID = 5
REG_TORQUE = 40
REG_ACC = 41            # 41 加速度，42 目标位置(2)，44 时间(2)，46 速度(2)
REG_LOCK = 55
REG_PRESENT_POS = 56

STEPS = 4096
CENTER = 2048


def packet(sid: int, instr: int, params: bytes = b"") -> bytes:
    length = len(params) + 2
    chk = (~(sid + length + instr + sum(params))) & 0xFF
    return bytes([0xFF, 0xFF, sid, length, instr]) + params + bytes([chk])


class ServoError(Exception):
    pass


class Bus:
    """一条舵机总线。所有读写串行化。"""

    def __init__(self, port) -> None:
        self.port = port
        self.lock = threading.Lock()

    def _xfer(self, sid: int, instr: int, params: bytes = b"", expect: Optional[int] = 0,
              timeout: float = 0.03) -> Optional[Tuple[int, bytes]]:
        with self.lock:
            self.port.reset_input_buffer()
            self.port.write(packet(sid, instr, params))
            if expect is None:
                return None
            end = time.monotonic() + timeout
            buf = b""
            while time.monotonic() < end:
                n = self.port.in_waiting
                if n:
                    buf += self.port.read(n)
                else:
                    time.sleep(0.0005)
                i = buf.find(b"\xff\xff")
                while i >= 0 and len(buf) >= i + 4:
                    rid, ln = buf[i + 2], buf[i + 3]
                    if len(buf) < i + 4 + ln:
                        break
                    body = buf[i + 2:i + 4 + ln]
                    if rid == sid and ln == expect + 2 and (~sum(body[:-1])) & 0xFF == body[-1]:
                        return body[2], bytes(body[3:-1])
                    buf = buf[i + 2:]
                    i = buf.find(b"\xff\xff")
            return None

    def ping(self, sid: int) -> bool:
        return self._xfer(sid, PING, expect=0, timeout=0.02) is not None

    def read_pos(self, sid: int) -> int:
        r = self._xfer(sid, READ, bytes([REG_PRESENT_POS, 2]), expect=2)
        if r is None:
            raise ServoError(f"舵机 ID {sid} 没有回应")
        d = r[1]
        return d[0] | d[1] << 8

    def write(self, sid: int, addr: int, data: bytes, ack: bool = True) -> None:
        r = self._xfer(sid, WRITE, bytes([addr]) + data, expect=0 if ack else None)
        if ack and r is None:
            raise ServoError(f"舵机 ID {sid} 写入没有回应")

    def move(self, sid: int, pos: int, speed: int = 1200, acc: int = 40) -> None:
        pos = max(0, min(STEPS - 1, int(pos)))
        speed = max(0, min(3400, int(speed)))
        self.write(sid, REG_ACC, bytes([acc & 0xFF, pos & 0xFF, pos >> 8, 0, 0, speed & 0xFF, speed >> 8]))

    def torque(self, sid: int, on: bool) -> None:
        self.write(sid, REG_TORQUE, bytes([1 if on else 0]))

    def change_id(self, old: int, new: int) -> None:
        self.write(old, REG_LOCK, bytes([0]))
        self.write(old, REG_ID, bytes([new]), ack=False)
        time.sleep(0.05)
        if not self.ping(new):
            raise ServoError(f"改完后 ID {new} 没回应")
        self.write(new, REG_LOCK, bytes([1]))


class MockServoPort:
    """模拟总线上的两个舵机，按协议解析和回包，没有硬件也能跑网页。"""

    def __init__(self, ids=(1, 2)) -> None:
        self.s = {i: {"pos": CENTER, "goal": CENTER, "spd": 1200, "t": time.time()} for i in ids}
        self.out = b""

    def _step(self) -> None:
        now = time.time()
        for v in self.s.values():
            dt, v["t"] = now - v["t"], now
            step = max(1, int(v["spd"] * dt))
            v["pos"] += max(-step, min(step, v["goal"] - v["pos"]))

    def write(self, data: bytes) -> int:
        self._step()
        sid, ln, instr = data[2], data[3], data[4]
        params = data[5:5 + ln - 2]
        if sid not in self.s:
            return len(data)
        v, reply = self.s[sid], b""
        if instr == WRITE and params[0] == REG_ACC:
            v["goal"], v["spd"] = params[2] | params[3] << 8, max(50, params[6] | params[7] << 8)
        elif instr == READ and params[0] == REG_PRESENT_POS:
            reply = bytes([v["pos"] & 0xFF, v["pos"] >> 8])[:params[1]]
        body = bytes([sid, len(reply) + 2, 0]) + reply
        self.out += b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])
        return len(data)

    def read(self, n: int = 1) -> bytes:
        d, self.out = self.out[:n], self.out[n:]
        return d

    @property
    def in_waiting(self) -> int:
        self._step()
        return len(self.out)

    def reset_input_buffer(self) -> None:
        self.out = b""

    def close(self) -> None:
        pass


class Gimbal:
    """角度接口：0° = 正前方（pan_center / tilt_center 对应的舵机原始位置）。"""

    def __init__(self, port: str, pan_id: int = 1, tilt_id: int = 2, pan_center: int = CENTER,
                 tilt_center: int = CENTER, tilt_limit: float = 60.0, speed: int = 1200, pan_invert: bool = False,
                 tilt_invert: bool = False, mock: bool = False) -> None:
        self.port_name = port
        self.ids = {"pan": pan_id, "tilt": tilt_id}
        self.center = {"pan": pan_center, "tilt": tilt_center}
        self.tilt_limit = tilt_limit
        self.sign = {"pan": -1 if pan_invert else 1, "tilt": -1 if tilt_invert else 1}
        self.speed = speed
        self.mock = mock
        self.bus: Optional[Bus] = None
        self._sweep_stop = threading.Event()

    def open(self) -> None:
        if self.mock:
            port = MockServoPort((self.ids["pan"], self.ids["tilt"]))
        else:
            import serial  # pyserial
            port = serial.Serial(self.port_name, 1000000, timeout=0.02)
        self.bus = Bus(port)

    # 角度 ↔ 舵机原始位置
    # 约定：水平角左转为正、俯仰角抬头为正；装反了用 pan_invert / tilt_invert 翻过来
    def _to_pos(self, role: str, deg: float) -> int:
        return int(round(self.center[role] + self.sign[role] * deg * STEPS / 360.0))

    def _to_deg(self, role: str, pos: int) -> float:
        return round(self.sign[role] * (pos - self.center[role]) * 360.0 / STEPS, 1)

    def pan_range(self) -> Tuple[float, float]:
        """水平舵机能转到的角度范围（原始位置 0~4095，合起来正好 360°）。"""
        a, b = self._to_deg("pan", 0), self._to_deg("pan", STEPS - 1)
        return min(a, b), max(a, b)

    def _clamp(self, role: str, deg: float) -> float:
        if role == "pan":
            lo, hi = self.pan_range()
        else:
            lo, hi = -self.tilt_limit, self.tilt_limit
        return max(lo, min(hi, float(deg)))

    def goto(self, pan: Optional[float] = None, tilt: Optional[float] = None,
             speed: Optional[int] = None) -> Dict[str, Any]:
        done = {}
        for role, val in (("pan", pan), ("tilt", tilt)):
            if val is None:
                continue
            a = self._clamp(role, val)
            self.bus.move(self.ids[role], self._to_pos(role, a), speed or self.speed)
            done[role] = a
        return {"ok": True, "target": done}

    def nudge(self, dpan: float = 0.0, dtilt: float = 0.0) -> Dict[str, Any]:
        cur = self.angles()
        return self.goto(cur["pan"] + dpan if dpan else None, cur["tilt"] + dtilt if dtilt else None)

    def angles(self) -> Dict[str, float]:
        return {r: self._to_deg(r, self.bus.read_pos(self.ids[r])) for r in ("pan", "tilt")}

    def sweep(self, speed: int = 600) -> Dict[str, Any]:
        """环视一圈：水平舵机从一端转到另一端（共 360°），再回到正前方。后台执行，可被 stop 打断。"""
        self._sweep_stop.clear()

        def run() -> None:
            lo, hi = self.pan_range()
            for target in (lo, hi, 0.0):
                if self._sweep_stop.is_set():
                    return
                self.goto(pan=target, speed=speed)
                t_end = time.monotonic() + 15
                while time.monotonic() < t_end and not self._sweep_stop.is_set():
                    if abs(self.angles()["pan"] - target) < 2:
                        break
                    time.sleep(0.1)

        threading.Thread(target=run, daemon=True).start()
        return {"ok": True, "msg": "开始环视一圈"}

    def stop(self) -> Dict[str, Any]:
        """原地停住：把目标设为当前位置。"""
        self._sweep_stop.set()
        for role in ("pan", "tilt"):
            try:
                sid = self.ids[role]
                self.bus.move(sid, self.bus.read_pos(sid), 1000, 254)
            except ServoError:
                pass
        return {"ok": True}

    def state(self) -> Dict[str, Any]:
        out: Dict[str, Any] = {"port": self.port_name, "mock": self.mock, "pan_range": self.pan_range(),
                               "tilt_limit": self.tilt_limit}
        try:
            out.update(self.angles())
            out["ok"] = True
        except ServoError as exc:
            out.update(ok=False, error=str(exc))
        return out

    def close(self) -> None:
        self._sweep_stop.set()
        if self.bus:
            self.bus.port.close()
