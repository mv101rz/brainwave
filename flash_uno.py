#!/usr/bin/env python3
"""Upload a compiled sketch (.hex) to the Arduino UNO from the Pi (no avrdude needed).
    sudo systemctl stop ball_sorter ; python3 flash_uno.py sketch.hex backup.hex
Saves what is on the board to backup.hex first, writes, then reads back and compares."""
import glob
import sys
import time

import serial

PAGE, APP = 128, 32256                      # UNO: 32 KB minus the 512 B bootloader


def read_hex(path):
    img, top = bytearray(b"\xff" * APP), 0
    for line in open(path):
        raw = bytes.fromhex(line.strip()[1:])
        if sum(raw) & 255:
            raise ValueError("bad checksum in the hex file")
        n, addr, kind = raw[0], raw[1] << 8 | raw[2], raw[3]
        if kind == 0:
            if addr + n > APP:
                raise ValueError("sketch too big")
            img[addr:addr + n] = raw[4:4 + n]
            top = max(top, addr + n)
        elif kind == 1:
            break
    if not top:
        raise ValueError("empty hex file")
    return bytes(img), (top + PAGE - 1) // PAGE * PAGE


def write_hex(path, data):
    with open(path, "w") as f:
        for a in range(0, len(data), 16):
            r = bytes([16, a >> 8, a & 255, 0]) + data[a:a + 16]
            f.write(":" + (r + bytes([-sum(r) & 255])).hex().upper() + "\n")
        f.write(":00000001FF\n")


class Uno:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=0.25)
        time.sleep(0.3)
        for wait in (0.05, 0.1, 0.2, 0.3, 0.05, 0.1, 0.2, 0.3):
            self.s.dtr = False
            time.sleep(0.3)
            self.s.reset_input_buffer()
            self.s.dtr = True                        # reset -> bootloader (listens ~1 s)
            time.sleep(wait)
            for _ in range(4):
                self.s.write(b"\x30\x20")
                got = self.s.read(2)
                if got == b"\x14\x10":
                    while self.s.read(2):            # answers to earlier tries
                        pass
                    try:
                        self.cmd(b"\x30")
                        if self.cmd(b"\x75", 3) == b"\x1e\x95\x0f":
                            return
                    except RuntimeError as e:
                        print("retry:", e)
                        break
                elif got:
                    self.s.reset_input_buffer()
        raise RuntimeError("the UNO bootloader does not answer")

    def cmd(self, data, n=0):
        self.s.write(data + b"\x20")
        r = self.s.read(n + 2)
        if len(r) != n + 2 or r[:1] != b"\x14" or r[-1:] != b"\x10":
            raise RuntimeError(f"bad answer to {data[:4].hex()}: {r[:8].hex()}")
        return r[1:-1]

    def at(self, a):
        self.cmd(bytes([0x55, a // 2 & 255, a // 2 >> 8]))

    def read(self, size):
        out = b""
        for a in range(0, size, PAGE):
            self.at(a)
            out += self.cmd(bytes([0x74, 0, PAGE, 0x46]), PAGE)
        return out

    def write(self, data):
        for a in range(0, len(data), PAGE):
            self.at(a)
            self.cmd(bytes([0x64, 0, PAGE, 0x46]) + data[a:a + PAGE])


def main():
    img, size = read_hex(sys.argv[1])
    u = Uno(sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))[0])
    old = u.read(APP)
    if old[:size] == img[:size]:
        print("ARDUINO already up to date")
    else:
        write_hex(sys.argv[2], old)
        print("old sketch saved in", sys.argv[2], "- knows N message:", b"NOBALL," in old)
        u.write(img[:size])
        if u.read(size) != img[:size]:
            raise SystemExit("VERIFY FAILED - run it again")
        print("ARDUINO flashed and verified,", size, "bytes")
    u.cmd(b"\x51")


if __name__ == "__main__":
    main()
