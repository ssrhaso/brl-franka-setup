#!/usr/bin/env python3
"""Small tool for the Robotiq 2F gripper on the BRL Panda (USB to RS-485, Modbus RTU).

Use:  python3 robotiq_gripper.py status      (read-only)
      python3 robotiq_gripper.py activate    (the fingers open and close fully, once)
      python3 robotiq_gripper.py open
      python3 robotiq_gripper.py close       (closes until it holds an object or is shut)
      python3 robotiq_gripper.py goto 120    (0 = open, 255 = closed)

Speed and force are low by default. Keep fingers away from the gripper.
"""
import sys
import time

import serial

PORT = "/dev/ttyUSB0"
SLAVE = 9
SPEED = 60   # 0 to 255
FORCE = 40   # 0 to 255


def crc16(data: bytes) -> bytes:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return bytes([crc & 0xFF, crc >> 8])


class Gripper:
    def __init__(self, port: str = PORT):
        self.ser = serial.Serial(port, 115200, timeout=0.5)

    def _send(self, payload: bytes, reply_len: int) -> bytes:
        self.ser.reset_input_buffer()
        self.ser.write(payload + crc16(payload))
        return self.ser.read(reply_len)

    def _write(self, action: int, pos: int, speed: int, force: int) -> None:
        # Write 3 registers from 0x03E8: [action, 0], [0, position], [speed, force]
        body = bytes([SLAVE, 0x10, 0x03, 0xE8, 0x00, 0x03, 0x06, action, 0, 0, pos, speed, force])
        self._send(body, 8)

    def status(self) -> dict:
        r = self._send(bytes([SLAVE, 0x03, 0x07, 0xD0, 0x00, 0x03]), 11)
        if len(r) < 11 or r[:2] != bytes([SLAVE, 0x03]) or crc16(r[:-2]) != r[-2:]:
            raise RuntimeError("no valid reply from the gripper (check power and the USB cable)")
        st = r[3]
        return {
            "activated": (st & 1) == 1 and ((st >> 4) & 3) == 3,
            "moving": ((st >> 3) & 1) == 1 and ((st >> 6) & 3) == 0,
            "object": {0: "moving", 1: "object (opening)", 2: "object held", 3: "no object"}[(st >> 6) & 3],
            "fault": r[5],
            "position": r[7],
            "current_mA": r[8] * 10,
        }

    def activate(self) -> None:
        self._write(0x00, 0, 0, 0)  # reset
        time.sleep(0.5)
        self._write(0x01, 0, 0, 0)  # activate: the fingers open and close fully
        for _ in range(60):
            time.sleep(0.25)
            if self.status()["activated"]:
                return
        raise RuntimeError("activation did not finish")

    def goto(self, pos: int, speed: int = SPEED, force: int = FORCE) -> dict:
        pos = max(0, min(255, pos))
        self._write(0x09, pos, speed, force)  # activated + go to position
        time.sleep(0.2)
        for _ in range(40):
            s = self.status()
            if not s["moving"]:
                return s
            time.sleep(0.1)
        return self.status()


def main() -> int:
    if len(sys.argv) < 2 or sys.argv[1] not in ("status", "activate", "open", "close", "goto"):
        print(__doc__)
        return 1
    g = Gripper()
    cmd = sys.argv[1]
    if cmd == "activate":
        g.activate()
    elif cmd in ("open", "close", "goto"):
        if not g.status()["activated"]:
            print("The gripper is not activated. Run: activate")
            return 1
        target = {"open": 0, "close": 255}.get(cmd)
        if target is None:
            target = int(sys.argv[2])
        g.goto(target)
    print(g.status())
    return 0


if __name__ == "__main__":
    sys.exit(main())
