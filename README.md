# SortBot-4: Vision-Guided Colour-Sorting Robot Arm

Course project for **Introduction to Mechatronics**, Department of Mechatronics and Robotics Engineering, E-JUST.
Team: Omar Desoky (vision and laptop side), Ahmed AlaaAldin (ESP32 firmware and arm motion).

## Project brief
A desktop 4-DOF servo arm (base yaw, shoulder, elbow, wrist pitch) plus a gripper sorts small coloured boxes.
A USB webcam above the work area looks at a fixed pick spot. The laptop reads the colour of the box there
(red, green or blue) and sends it over USB serial to an ESP32. The ESP32 picks the box up, drops it at that
colour's place, and returns home. Then the next box can be placed.

**Mechanical model:** the arm is 3D-printed from
[Robotic Arm with Servo (Arduino)](https://makerworld.com/en/models/1134925-robotic-arm-with-servo-arduino#profileId-1135927)
on MakerWorld. All credit for the mechanical design goes to its designer. See that page for the licence.

## System architecture

```mermaid
flowchart LR
    CAM[USB webcam<br/>overhead] -->|USB video| PC
    subgraph PC[Laptop · Python + OpenCV]
        T[hsv_tuner.py<br/>colour calibration] -.->|hsv_ranges.json| D[detector.py<br/>HSV threshold · ROI · frame vote]
    end
    PC <-->|USB serial 115200<br/>R/G/B ↔ READY/BUSY/DONE| ESP[ESP32 DevKit<br/>command parser · pose sequencer<br/>smooth servo moves]
    ESP -->|PWM 50 Hz, GPIO| SERVOS[5 servos<br/>base · shoulder · elbow · wrist · gripper]
    PSU[6 V / 5 A supply] -->|servo power| SERVOS
    PSU -. common GND .- ESP
```

| Layer | Runs on | Does |
|---|---|---|
| Perception | Laptop | Thresholds the pick-spot region in HSV. Each frame gives a guess, and a colour is accepted only when 12 of the last 15 frames agree |
| Communication | USB serial | One-line text commands, with a handshake so each box is sent exactly once |
| Motion | ESP32 | Runs the taught pick → drop → home sequence for the received colour, moving the servos gradually instead of in one jump |
| Power | 6 V supply | Powers the servos directly (never from the ESP32), with a shared ground |

## Communication contract (laptop ↔ ESP32)
Full specification: [PROTOCOL.md](PROTOCOL.md). Both sides must follow it and change it only together.

- USB serial, **115200 baud, 8N1**. One ASCII line per message, ending in `\n`.

| Direction | Message | Meaning |
|---|---|---|
| Laptop → ESP32 | `R` / `G` / `B` | Box at the pick spot is red / green / blue: sort it |
| Laptop → ESP32 | `H` | Go to home pose (tests) |
| ESP32 → laptop | `READY` | At home, pick spot clear, ready for the next box (sent after boot and after every `DONE`) |
| ESP32 → laptop | `BUSY` | Command accepted, arm moving |
| ESP32 → laptop | `DONE` | Sequence finished, arm back home |
| ESP32 → laptop | `ERR <text>` | Unknown command, or command received while busy (ignored) |
| ESP32 → laptop | `# ...` | Debug text: the laptop ignores it |

```
ESP32: READY
PC:    G
ESP32: BUSY
ESP32: DONE
ESP32: READY
```

Rules: the laptop sends a colour only after `READY`, one per box. Opening the port resets the ESP32, so the
laptop waits for `READY` instead of a fixed delay.

## Repository layout
```
PROTOCOL.md          laptop ↔ ESP32 contract
vision/hsv_tuner.py  live HSV range calibration, saves hsv_ranges.json
vision/detector.py   colour detection + serial link (--dry-run fakes the ESP32)
firmware/            ESP32 sketch (coming)
```

## Quick start (laptop)
```bash
pip install opencv-python pyserial numpy
cd vision
python3 detector.py --dry-run   # test without the arm (generic default colour ranges)
python3 detector.py --port /dev/ttyUSB0
```

**Colour tuning is the last step.** Do it in the demo room, with the final camera mount,
lighting and boxes: `python3 hsv_tuner.py`, lock exposure/WB (`e`, `w`), save `r`, `g`, `b`.
The saved `hsv_ranges.json` overrides the defaults in `detector.py` per colour. Re-check
`MIN_FRACTION` and the vote settings at the same time.

### No webcam? Use a phone
- **IP Webcam** (Android) or a similar app: start the server, then pass the stream URL,
  e.g. `--camera http://192.168.1.5:8080/video`. Laptop and phone must be on the same Wi-Fi.
  Lock exposure and white balance in the app (the tuner's `e`/`w` keys only work on USB cameras).
- **DroidCam** (iPhone or Android): no laptop driver needed, use its built-in stream
  `--camera http://PHONE_IP:4747/video`. Only one client at a time: close any browser tab
  showing the stream, and don't run the tuner and detector together.
- Mount the phone rigidly above the pick spot and keep it on the charger.
