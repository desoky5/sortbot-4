#!/usr/bin/env python3
"""SortBot colour detector: reads the box colour at the pick spot and sends it to the Arduino.

Usage:
  python3 detector.py --dry-run              # no Arduino: fakes the arm's replies
  python3 detector.py --port /dev/ttyACM0    # real Arduino
  add --camera http://PHONE_IP:8080/video     # phone as camera (IP Webcam app)

Colour ranges come from hsv_ranges.json (hsv_tuner.py). Until that is tuned in the
demo room, generic DEFAULT_RANGES are used. Protocol: ../PROTOCOL.md

Keys (click the image window first):
  arrow keys / drag   move the region of interest (ROI) over the pick spot
  + / -               make the ROI bigger / smaller
  s                   save the ROI to roi.json
  q or Esc            quit
"""
import argparse
import json
import time
from collections import Counter, deque
from pathlib import Path

import cv2
import numpy as np

from hsv_tuner import hsv_mask, open_camera

HERE = Path(__file__).parent
RANGES_FILE = HERE / "hsv_ranges.json"
ROI_FILE = HERE / "roi.json"
WIN = "SortBot detector"
COMMANDS = {"red": "R", "green": "G", "blue": "B"}
DRAW = {"red": (0, 0, 255), "green": (0, 200, 0), "blue": (255, 0, 0)}

# Generic starting ranges [h_min, h_max, s_min, s_max, v_min, v_max] (OpenCV H is 0-179).
# Good enough for development; the final step is tuning hsv_ranges.json under the
# demo room's lighting, which overrides these per colour.
DEFAULT_RANGES = {
    "red":   [170, 10, 100, 255, 70, 255],   # h_min > h_max: wraps through 0
    "green": [40, 85, 80, 255, 50, 255],
    "blue":  [95, 130, 100, 255, 50, 255],
}

# Decision parameters: tune these on the real setup.
MIN_FRACTION = 0.30   # a colour must cover at least this share of the ROI
VOTE_FRAMES = 15      # look at the last N frames ...
VOTE_NEEDED = 12      # ... and need this many to agree
SETTLE_TIME = 0.5     # s after READY before voting (phone stream lags the real scene)


# --------------------------------------------------------------------------
# TODO 1: how much of the ROI is each colour?
# --------------------------------------------------------------------------
def colour_fractions(roi_bgr, ranges):
    """Return {"red": 0.0-1.0, "green": ..., "blue": ...}.

    Each value is the share of ROI pixels inside that colour's HSV range.
    Hints:
      - convert roi_bgr to HSV with cv2.cvtColor
      - hsv_mask(hsv, *ranges[name]) gives a 0/255 image for one colour
      - the share of white pixels = (number of 255s) / (number of pixels)
      - optional: cv2.medianBlur(mask, 5) removes salt-and-pepper noise first
    """
    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    total = hsv.shape[0] * hsv.shape[1]
    fractions = {}
    for name, rng in ranges.items():
        mask = cv2.medianBlur(hsv_mask(hsv, *rng), 5)
        fractions[name] = cv2.countNonZero(mask) / total
    return fractions


# --------------------------------------------------------------------------
# TODO 2: one frame's guess, then a vote over many frames
# --------------------------------------------------------------------------
def frame_guess(fractions):
    """Return the colour name for this frame, or None if no box / unclear.

    Rule: the colour with the largest fraction wins, but only if that fraction
    is at least MIN_FRACTION. Otherwise return None (empty spot, or the arm).
    """
    if not fractions:
        return None
    name = max(fractions, key=fractions.get)
    return name if fractions[name] >= MIN_FRACTION else None


def vote(history):
    """history is a deque of the last VOTE_FRAMES guesses (names or None).

    Return a colour only if the deque is full and at least VOTE_NEEDED of
    its entries are that same colour. Otherwise return None.
    Hint: collections.Counter(history).most_common(1)
    """
    if len(history) < history.maxlen:
        return None
    name, count = Counter(history).most_common(1)[0]
    return name if name is not None and count >= VOTE_NEEDED else None


# --------------------------------------------------------------------------
# Serial link (done). Both classes have the same two methods.
# --------------------------------------------------------------------------
class SerialLink:
    def __init__(self, port, baud=115200):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0)
        # Reset the Uno on purpose (DTR low -> high) so it always starts at HOME and
        # sends READY, even if the port was set not to reset on open (teach.py does that).
        self.ser.dtr = False
        time.sleep(0.1)
        self.ser.dtr = True
        self.buf = b""

    def send(self, line):
        self.ser.write((line + "\n").encode())

    def read_line(self):
        """Return one complete line from the Arduino (without newline), or None."""
        self.buf += self.ser.read(256)
        if b"\n" not in self.buf:
            return None
        line, self.buf = self.buf.split(b"\n", 1)
        line = line.decode(errors="replace").strip()
        if line.startswith("#"):          # Arduino debug output
            print(f"  uno {line}")
            return self.read_line()
        return line or self.read_line()


class FakeLink:
    """Pretends to be the Arduino: READY at start, then BUSY, DONE, READY per command."""

    def __init__(self, move_time=3.0):
        self.queue = deque([(time.time() + 1.0, "READY")])
        self.move_time = move_time

    def send(self, line):
        now = time.time()
        self.queue += [(now, "BUSY"), (now + self.move_time, "DONE"),
                       (now + self.move_time, "READY")]

    def read_line(self):
        if self.queue and self.queue[0][0] <= time.time():
            return self.queue.popleft()[1]
        return None


# --------------------------------------------------------------------------
# ROI helpers (done)
# --------------------------------------------------------------------------
def load_roi(w, h):
    if ROI_FILE.exists():
        return json.loads(ROI_FILE.read_text())
    return {"x": w // 2 - 40, "y": h // 2 - 40, "size": 80}


def clamp_roi(roi, w, h):
    roi["size"] = int(np.clip(roi["size"], 20, min(w, h)))
    roi["x"] = int(np.clip(roi["x"], 0, w - roi["size"]))
    roi["y"] = int(np.clip(roi["y"], 0, h - roi["size"]))


def draw(view, roi, fractions, guess, state, sent):
    x, y, s = roi["x"], roi["y"], roi["size"]
    cv2.rectangle(view, (x, y), (x + s, y + s), DRAW.get(guess, (255, 255, 255)), 2)
    lines = [f"state: {state}" + (f"   last sent: {sent}" if sent else "")]
    lines += [f"{n:5s} {100 * f:5.1f}%" for n, f in fractions.items()]
    for i, text in enumerate(lines):
        org = (10, 25 + 22 * i)
        cv2.putText(view, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(view, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)


def main():
    ap = argparse.ArgumentParser(description="SortBot colour detector")
    ap.add_argument("--camera", default="0",
                    help="N for /dev/videoN, or a phone stream URL")
    ap.add_argument("--port", help="Arduino serial port, e.g. /dev/ttyACM0")
    ap.add_argument("--dry-run", action="store_true", help="no Arduino, fake its replies")
    args = ap.parse_args()
    if not (args.port or args.dry_run):
        raise SystemExit("Give --port /dev/ttyACM0 or --dry-run")
    tuned = json.loads(RANGES_FILE.read_text()) if RANGES_FILE.exists() else {}
    ranges = {**DEFAULT_RANGES, **tuned}
    untuned = [c for c in DEFAULT_RANGES if c not in tuned]
    if untuned:
        print(f"Using DEFAULT ranges for {', '.join(untuned)}: tune them with hsv_tuner.py "
              "in the demo room before the demo")

    cap = open_camera(args.camera)
    ok, frame = cap.read()
    if not ok:
        raise SystemExit("Camera gives no frames")
    H, W = frame.shape[:2]
    roi = load_roi(W, H)

    def on_mouse(event, mx, my, flags, _):
        if event == cv2.EVENT_LBUTTONDOWN or (event == cv2.EVENT_MOUSEMOVE
                                              and flags & cv2.EVENT_FLAG_LBUTTON):
            roi["x"], roi["y"] = mx - roi["size"] // 2, my - roi["size"] // 2
    cv2.namedWindow(WIN)
    cv2.setMouseCallback(WIN, on_mouse)

    link = FakeLink() if args.dry_run else SerialLink(args.port)
    history = deque(maxlen=VOTE_FRAMES)
    state = "WAIT_READY"   # WAIT_READY -> DETECTING -> WAIT_DONE -> WAIT_READY ...
    sent = None
    settle_until = 0.0     # ignore votes until this time (stream delay after READY)
    print(__doc__)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("Camera stopped sending frames")
                break
            clamp_roi(roi, W, H)
            x, y, s = roi["x"], roi["y"], roi["size"]
            fractions = colour_fractions(frame[y:y + s, x:x + s], ranges)
            guess = frame_guess(fractions)
            if time.time() >= settle_until:   # lagged frames after READY must not vote
                history.append(guess)

            reply = link.read_line()
            if reply:
                print(f"  uno -> {reply}")

            # ------------------------------------------------------------------
            # TODO 3: the protocol state machine (see ../PROTOCOL.md)
            #   WAIT_READY: when reply == "READY": clear history, go DETECTING
            #   DETECTING:  colour = vote(history); if one: link.send(COMMANDS[colour]),
            #               remember it in `sent`, print it, go WAIT_DONE
            #   WAIT_DONE:  when reply == "DONE": go WAIT_READY
            #   any state:  if reply starts with "ERR": print it
            # Why clear history on READY: frames from before/while the arm moved
            # must not vote for the next box. With a phone stream (Wi-Fi delay),
            # also ignore votes for ~0.5 s after READY: use time.time().
            # ------------------------------------------------------------------
            if reply == "READY":
                # From any state: a READY also covers a missed DONE or an Arduino reset.
                history.clear()
                settle_until = time.time() + SETTLE_TIME
                state = "DETECTING"
            elif reply == "DONE" and state == "WAIT_DONE":
                state = "WAIT_READY"
            elif reply and reply.startswith("ERR"):
                print(f"  Arduino error: {reply}")

            if state == "DETECTING" and time.time() >= settle_until:
                colour = vote(history)
                if colour:
                    link.send(COMMANDS[colour])
                    sent = colour
                    print(f"  sent {COMMANDS[colour]} ({colour})")
                    state = "WAIT_DONE"

            view = frame.copy()
            draw(view, roi, fractions, guess, state, sent)
            cv2.imshow(WIN, view)

            code = cv2.waitKeyEx(1)
            key = chr(code & 0xFF) if code != -1 else "\0"
            if key == "q" or code == 27:
                break
            elif key in "+=":
                roi["size"] += 10
            elif key == "-":
                roi["size"] -= 10
            elif key == "s":
                ROI_FILE.write_text(json.dumps(roi) + "\n")
                print(f"  saved ROI {roi}")
            elif code in (65361, 2424832):  # left
                roi["x"] -= 5
            elif code in (65363, 2555904):  # right
                roi["x"] += 5
            elif code in (65362, 2490368):  # up
                roi["y"] -= 5
            elif code in (65364, 2621440):  # down
                roi["y"] += 5
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
