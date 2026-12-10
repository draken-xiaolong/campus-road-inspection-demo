"""python3 -m unittest discover tests —— 不需要硬件。"""
import struct
import time
import unittest

from car_demo.chassis import Chassis, make_command
from car_demo.gimbal import PING, Gimbal, packet


class ChassisTest(unittest.TestCase):
    def test_frame(self):
        f = make_command(-10, 20)
        start, steer, speed, chk = struct.unpack("<HhhH", f)
        self.assertEqual((start, steer, speed), (0xABCD, -10, 20))
        self.assertEqual(chk, (0xABCD ^ (-10 & 0xFFFF) ^ 20) & 0xFFFF)

    def test_drive_cap_and_deadman(self):
        c = Chassis("mock", max_rpm=30, mock=True)
        c.open()
        r = c.drive(100, 0)
        self.assertEqual(r["speed"], 30)              # 限速
        self.assertEqual(c.drive(0, 10)["steer"], -10)  # 左转 → steer 为负
        time.sleep(0.15)
        self.assertEqual(c.port.last, (-10, 0))
        time.sleep(0.6)                                # 不续命 → 自动停
        self.assertEqual(c.port.last, (0, 0))
        c.close()


class GimbalTest(unittest.TestCase):
    def test_ping_packet(self):
        self.assertEqual(packet(1, PING), bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]))  # 飞特手册示例

    def test_full_turn_range(self):
        g = Gimbal("mock", pan_center=3025, mock=True)
        g.open()
        lo, hi = g.pan_range()
        self.assertAlmostEqual(hi - lo, 360, delta=0.5)
        g.goto(pan=30, speed=3400)
        time.sleep(0.4)
        self.assertAlmostEqual(g.angles()["pan"], 30, delta=1)
        self.assertEqual(g.goto(pan=999)["target"]["pan"], hi)  # 超出范围截到边界


if __name__ == "__main__":
    unittest.main()
