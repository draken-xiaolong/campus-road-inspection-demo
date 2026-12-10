"""改舵机 ID：总线上只接一个舵机时运行。出厂都是 ID 1，俯仰舵机要改成 2。

    python3 tools/set_id.py /dev/ttyACM0 1 2
"""
import sys

import serial

sys.path.insert(0, __file__.rsplit("/tools/", 1)[0])
from car_demo.gimbal import Bus  # noqa: E402

if __name__ == "__main__":
    dev, old, new = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
    bus = Bus(serial.Serial(dev, 1000000, timeout=0.02))
    if not bus.ping(old):
        sys.exit(f"ID {old} 没回应：检查 12V 供电和接线")
    if bus.ping(new):
        sys.exit(f"总线上已经有 ID {new}，先只接一个舵机")
    bus.change_id(old, new)
    print(f"ID {old} → {new} 完成（断电保留）")
