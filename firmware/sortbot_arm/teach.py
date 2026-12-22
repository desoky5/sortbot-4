#!/usr/bin/env python3
"""Send teaching commands to sortbot_arm.ino WITHOUT resetting the Uno.

Normally opening the serial port resets the Uno, which sends the arm home and
loses the pose being taught. This tool keeps DTR low (and turns off hang-up on
close), so the arm stays where it is between calls.

Usage:
  python3 teach.py P                    # print current angles
  python3 teach.py "J 1 100" P          # move shoulder to 100, then print
  python3 teach.py "J 0 30" "J 3 70"    # several commands in order
  python3 teach.py R                    # run a full sort for red (waits for READY)

Joints: 0 base, 1 shoulder, 2 elbow, 3 wrist, 4 gripper.
"""
import subprocess
import sys
import time

import serial

PORT = "/dev/ttyACM0"


def open_no_reset():
    # The Uno resets when DTR goes from low to high. With HUPCL off, DTR is not
    # dropped when the port closes, so it is already high at the next open and
    # nothing changes: no reset. (Only the very first open after plugging in resets.)
    subprocess.run(["stty", "-F", PORT, "-hupcl"], check=False)
    return serial.Serial(PORT, 115200, timeout=0.1)


def run(s, cmd):
    print(f"> {cmd}")
    s.write((cmd + "\n").encode())
    long_cmd = cmd in ("R", "G", "B", "H")
    end = time.time() + (60 if long_cmd else 15)
    quiet_after = None
    while time.time() < end:
        raw = s.readline()
        if raw:
            line = raw.decode(errors="replace").rstrip()
            print(f"  uno: {line}")
            if "at home" in line:
                print("  !! the Uno restarted: the arm went back to HOME")
            if long_cmd and line == "READY":
                return
            if not long_cmd and (line.startswith("# ") or line.startswith("ERR")):
                quiet_after = time.time() + 0.3   # a reply came; collect any extra line
        elif quiet_after and time.time() > quiet_after:
            return


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    with open_no_reset() as s:
        time.sleep(0.1)
        s.reset_input_buffer()
        for cmd in sys.argv[1:]:
            run(s, cmd.strip().upper())


if __name__ == "__main__":
    main()
