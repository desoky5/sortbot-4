# SortBot-4: Vision-Guided Colour-Sorting Robot Arm

Course project for **Introduction to Mechatronics**, Department of Mechatronics and Robotics Engineering, E-JUST.
Team: Omar Desoky (vision and laptop side), Ahmed AlaaAldin (Arduino firmware and arm motion).

## Project brief
A desktop 4-DOF servo arm (base yaw, shoulder, elbow, wrist pitch) plus a gripper sorts small coloured boxes.
A USB webcam above the work area looks at a fixed pick spot. The laptop reads the colour of the box there
(red, green or blue) and sends it over USB serial to an Arduino. The Arduino picks the box up, drops it at that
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
    PC <-->|USB serial 115200<br/>R/G/B ↔ READY/BUSY/DONE| UNO[Arduino Uno<br/>command parser · pose sequencer<br/>smooth servo moves]
    UNO -->|PWM 50 Hz, Servo library| SERVOS[5 servos<br/>base · shoulder · elbow · wrist · gripper]
    PSU[6 V / 5 A supply] -->|servo power| SERVOS
    PSU -. common GND .- UNO
```

| Layer | Runs on | Does |
|---|---|---|
| Perception | Laptop | Thresholds the pick-spot region in HSV. Each frame gives a guess, and a colour is accepted only when 12 of the last 15 frames agree |
| Communication | USB serial | One-line text commands, with a handshake so each box is sent exactly once |
| Motion | Arduino | Runs the taught pick → drop → home sequence for the received colour, moving the servos gradually instead of in one jump |
| Power | 6 V supply | Powers the servos directly (never from the Uno 5V pin), with a shared ground |

## Communication contract (laptop ↔ Arduino)
Full specification: [PROTOCOL.md](PROTOCOL.md). Both sides must follow it and change it only together.

- USB serial, **115200 baud, 8N1**. One ASCII line per message, ending in `\n`.

| Direction | Message | Meaning |
|---|---|---|
| Laptop → Arduino | `R` / `G` / `B` | Box at the pick spot is red / green / blue: sort it |
| Laptop → Arduino | `H` | Go to home pose (tests) |
| Arduino → laptop | `READY` | At home, pick spot clear, ready for the next box (sent after boot and after every `DONE`) |
| Arduino → laptop | `BUSY` | Command accepted, arm moving |
| Arduino → laptop | `DONE` | Sequence finished, arm back home |
| Arduino → laptop | `ERR <text>` | Unknown command, or command received while busy (ignored) |
| Arduino → laptop | `# ...` | Debug text: the laptop ignores it |

```
Arduino: READY
PC:    G
Arduino: BUSY
Arduino: DONE
Arduino: READY
```

Rules: the laptop sends a colour only after `READY`, one per box. Opening the port resets the Arduino, so the
laptop waits for `READY` instead of a fixed delay.

## Repository layout
```
PROTOCOL.md                    laptop ↔ Arduino contract
vision/hsv_tuner.py            live HSV range calibration, saves hsv_ranges.json
vision/detector.py             colour detection + serial link (--dry-run fakes the Arduino)
firmware/sortbot_arm/          Arduino Uno sketch: protocol, taught poses, smooth servo moves
firmware/sortbot_arm/teach.py  jog joints and print angles without resetting the Uno
firmware/servo_test/           servo bring-up sketch + laptop sweep script
kinematics/arm_fk.m            forward kinematics + workspace (MATLAB, Robotics Toolbox)
kinematics/figures/            3-D arm plot, taught poses, workspace (PNG)
report/                        project report (LaTeX source + PDF)
SortBot4_slides/               presentation (Beamer source, figures + PDF)
```

## Quick start (laptop)
```bash
pip install opencv-python pyserial numpy
cd vision
python3 detector.py --dry-run   # test without the arm (generic default colour ranges)
python3 detector.py --port /dev/ttyACM0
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

## Team roles
| Member | Responsibility |
|---|---|
| **Ahmed AlaaAldin** | Mechanical fabrication and assembly of the arm, servo motors, and the electrical system (power supply and wiring) |
| **Omar Desoky** | Vision (colour detection and serial link on the laptop) and the Arduino firmware |
