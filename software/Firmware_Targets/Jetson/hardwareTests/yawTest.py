import math
import struct
from smbus2 import SMBus, i2c_msg

BUS = 10
ADDR = 0x54
TARGET_ANGLE = 0x01
CURRENT_ANGLE = 0x05

target = math.radians(5.0)

with SMBus(BUS) as bus:
    payload = bytes([TARGET_ANGLE]) + struct.pack("<f", target)

    write = i2c_msg.write(ADDR, payload)
    bus.i2c_rdwr(write)

    print(f"sent target: {target:.4f} rad")