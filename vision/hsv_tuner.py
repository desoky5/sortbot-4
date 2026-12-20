#!/usr/bin/env python3
"""Live HSV threshold tuner for SortBot.

Usage:  python3 hsv_tuner.py [--camera 0]

Left: camera image (the box marks the sampling patch). Right: pixels that pass.
If H min > H max, the hue range wraps through 0 - that is how you select red.

Keys (click the image window first):
  r / g / b   save the current slider values as that colour's range
  1 / 2 / 3   load the saved red / green / blue range into the sliders
  e           toggle auto-exposure        [ / ]   exposure down / up (manual)
  w           toggle auto-white-balance   , / .   white balance cooler / warmer
  p           print mean HSV of the centre patch
  q or Esc    quit (camera goes back to automatic)
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

WIN = "SortBot HSV tuner"
CONFIG = Path(__file__).with_name("hsv_ranges.json")
SLIDERS = [("H min", 179, 0), ("H max", 179, 179),
           ("S min", 255, 80), ("S max", 255, 255),
           ("V min", 255, 50), ("V max", 255, 255)]
COLOURS = {"r": "red", "g": "green", "b": "blue"}
LOAD_KEYS = {"1": "red", "2": "green", "3": "blue"}
PATCH = 20  # half-size of the sampling patch, pixels

# V4L2 exposure modes, as OpenCV passes them to the driver
EXPOSURE_MANUAL, EXPOSURE_AUTO = 1, 3


def hsv_mask(hsv, h_min, h_max, s_min, s_max, v_min, v_max):
    """Mask of pixels in range. h_min > h_max means the hue wraps through 0."""
    def band(lo, hi):
        return cv2.inRange(hsv, (lo, s_min, v_min), (hi, s_max, v_max))

    if h_min <= h_max:
        return band(h_min, h_max)
    return cv2.bitwise_or(band(h_min, 179), band(0, h_max))


def mean_hsv(bgr):
    """Average in BGR, then convert: averaging hue itself breaks at the red wrap."""
    mean = np.uint8([[bgr.reshape(-1, 3).mean(axis=0).round()]])
    return tuple(int(x) for x in cv2.cvtColor(mean, cv2.COLOR_BGR2HSV)[0, 0])


class CameraControls:
    """Switches exposure and white balance between automatic and manual."""

    def __init__(self, cap):
        self.cap = cap
        self.auto_exp = self.auto_wb = True
        self.set_auto_exposure(True)
        self.set_auto_wb(True)

    def _set(self, prop, value, name):
        self.cap.set(prop, value)
        ok = self.cap.get(prop) == value
        if not ok:
            print(f"  ! camera did not accept {name} = {value:g}")
        return ok

    def set_auto_exposure(self, on):
        mode = EXPOSURE_AUTO if on else EXPOSURE_MANUAL
        if self._set(cv2.CAP_PROP_AUTO_EXPOSURE, mode, "exposure mode"):
            self.auto_exp = on

    def set_auto_wb(self, on):
        if self._set(cv2.CAP_PROP_AUTO_WB, int(on), "auto white balance"):
            self.auto_wb = on

    def nudge_exposure(self, factor):
        if self.auto_exp:
            print("  exposure is automatic: press e first")
            return
        old = self.cap.get(cv2.CAP_PROP_EXPOSURE)
        new = max(1, round(old * factor))
        if new == old:
            new += 1 if factor > 1 else 0
        self._set(cv2.CAP_PROP_EXPOSURE, new, "exposure")
        print(f"  exposure = {self.cap.get(cv2.CAP_PROP_EXPOSURE):g}")

    def nudge_wb(self, step):
        if self.auto_wb:
            print("  white balance is automatic: press w first")
            return
        new = self.cap.get(cv2.CAP_PROP_WB_TEMPERATURE) + step
        self._set(cv2.CAP_PROP_WB_TEMPERATURE, new, "white balance")
        print(f"  white balance = {self.cap.get(cv2.CAP_PROP_WB_TEMPERATURE):g} K")


def get_sliders():
    return [cv2.getTrackbarPos(name, WIN) for name, _, _ in SLIDERS]


def set_sliders(values):
    for (name, _, _), v in zip(SLIDERS, values):
        cv2.setTrackbarPos(name, WIN, v)


def main():
    ap = argparse.ArgumentParser(description="Live HSV threshold tuner")
    ap.add_argument("--camera", type=int, default=0, help="N in /dev/videoN")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"Cannot open /dev/video{args.camera}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    controls = CameraControls(cap)

    ranges = json.loads(CONFIG.read_text()) if CONFIG.exists() else {}
    print(__doc__)

    cv2.namedWindow(WIN)
    for name, top, start in SLIDERS:
        cv2.createTrackbar(name, WIN, start, top, lambda _: None)

    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                print("Camera stopped sending frames")
                break

            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = hsv_mask(hsv, *get_sliders())

            cy, cx = frame.shape[0] // 2, frame.shape[1] // 2
            h, s, v = mean_hsv(frame[cy - PATCH:cy + PATCH, cx - PATCH:cx + PATCH])

            view = frame.copy()
            cv2.rectangle(view, (cx - PATCH, cy - PATCH), (cx + PATCH, cy + PATCH),
                          (255, 255, 255), 1)
            lines = (f"patch H={h} S={s} V={v}   mask {100 * mask.mean() / 255:.1f}%",
                     f"exposure {'AUTO' if controls.auto_exp else 'LOCKED'}   "
                     f"white balance {'AUTO' if controls.auto_wb else 'LOCKED'}")
            for i, text in enumerate(lines):
                org = (10, 25 + 25 * i)
                cv2.putText(view, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
                cv2.putText(view, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            cv2.imshow(WIN, np.hstack([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))

            code = cv2.waitKey(1) & 0xFF
            key = chr(code)
            if key == "q" or code == 27:
                break
            elif key in COLOURS:
                ranges[COLOURS[key]] = get_sliders()
                CONFIG.write_text(json.dumps(ranges, indent=2) + "\n")
                print(f"  saved {COLOURS[key]}: {ranges[COLOURS[key]]}")
            elif key in LOAD_KEYS:
                if LOAD_KEYS[key] in ranges:
                    set_sliders(ranges[LOAD_KEYS[key]])
                else:
                    print(f"  no saved range for {LOAD_KEYS[key]} yet")
            elif key == "e":
                controls.set_auto_exposure(not controls.auto_exp)
            elif key == "w":
                controls.set_auto_wb(not controls.auto_wb)
            elif key in "[]":
                controls.nudge_exposure(0.8 if key == "[" else 1.25)
            elif key in ",.":
                controls.nudge_wb(-200 if key == "," else 200)
            elif key == "p":
                print(f"  patch mean: H={h} S={s} V={v}")
    finally:
        controls.set_auto_exposure(True)
        controls.set_auto_wb(True)
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
