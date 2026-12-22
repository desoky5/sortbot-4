#!/usr/bin/env python3
"""Drive servo_test.ino from the terminal instead of the Arduino IDE serial monitor.

Usage:
  python3 servo_test.py 0              # select base, sweep 60-120, detach
  python3 servo_test.py 0 1 2 3 4      # each servo in turn
  python3 servo_test.py 2 --cmd "a 120"   # select elbow, move it to 120, detach
  python3 servo_test.py 0 --cmd "a 30; a 150; a 90"   # several commands, ; separated
  --port /dev/ttyACM0 (default)

Close the IDE's Serial Monitor first: only one program should use the port.
"""
import argparse
import time

import serial

NAMES = ["base", "shoulder", "elbow", "wrist", "gripper"]


def drain(ser, seconds):
    """Print every line the Uno sends during `seconds`; return them."""
    lines, end = [], time.time() + seconds
    while time.time() < end:
        raw = ser.readline()
        if raw:
            line = raw.decode(errors="replace").rstrip()
            print(f"  uno: {line}")
            lines.append(line)
    return lines


def send(ser, cmd, wait):
    print(f"> {cmd}")
    ser.write((cmd + "\n").encode())
    return drain(ser, wait)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("servos", nargs="+", type=int, choices=range(5))
    ap.add_argument("--cmd", default="s", help='command(s) per servo: "s", "w" or "a <angle>", several separated by ;')
    ap.add_argument("--port", default="/dev/ttyACM0")
    args = ap.parse_args()

    with serial.Serial(args.port, 115200, timeout=0.1) as ser:
        print("Opening the port resets the Uno, waiting for the sketch ...")
        if not drain(ser, 2.5):
            raise SystemExit("No reply from the Uno: is servo_test.ino uploaded and the port free?")
        for i in args.servos:
            print(f"\n== servo {i}: {NAMES[i]} ==")
            send(ser, str(i), 1.0)
            for cmd in (c.strip() for c in args.cmd.split(";") if c.strip()):
                send(ser, cmd, 6.0 if cmd in ("s", "w") else 4.0)
            send(ser, "d", 0.5)
            if i != args.servos[-1]:
                time.sleep(1.0)


if __name__ == "__main__":
    main()
