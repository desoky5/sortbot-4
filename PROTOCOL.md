# SortBot serial protocol (laptop <-> Arduino)

Owners: laptop side / vision = Omar, Arduino side / arm = teammate.
Both sides must follow this file. Change it only together.

## Link
- USB serial, **115200 baud**, 8N1.
- Every message is one ASCII line ending in `\n`. Ignore `\r`. Upper case.

## Laptop -> Arduino
| Message | Meaning |
|---|---|
| `R` | Box at pick spot is red: pick it and drop it at the red place |
| `G` | Green |
| `B` | Blue |
| `H` | Go to home pose (optional, used for tests) |

## Arduino -> laptop
| Message | When |
|---|---|
| `READY` | Once after boot, after the arm reaches home. Also sent after every `DONE`. |
| `BUSY` | Right after accepting `R`/`G`/`B`/`H`, before moving. |
| `DONE` | Arm is back at home and the camera view of the pick spot is clear. |
| `ERR <text>` | Unknown command, or command received while busy (it is ignored). |

Any other line the Arduino prints (debug) must start with `#`; the laptop ignores those.

## Rules
1. The laptop sends a colour **only after `READY`**, and sends **one** command per box.
2. The Arduino ignores (and answers `ERR busy`) any colour received while moving.
3. Opening the port resets the Arduino (DTR). The laptop waits for `READY`, not a fixed delay.
4. The arm must be out of the camera's pick-spot view whenever it is at home.

## Example
```
Arduino: READY
PC:    G
Arduino: BUSY
Arduino: DONE
Arduino: READY
```

## Teaching commands (serial monitor only)
The laptop never sends these. They are for recording the poses in the firmware.

| Message | Reply | Meaning |
|---|---|---|
| `J <joint> <angle>` | `# <joint>=<angle>` | Move one joint smoothly (0 base, 1 shoulder, 2 elbow, 3 wrist, 4 gripper) |
| `P` | `# base b  arm {s, e, w}  gripper g (powered/off)` | Print the current angles, ready to paste into the sketch |
| `C` | `# gripper closed, holding` | Close the gripper and keep holding (grip test) |
| `O` | `# gripper open, off` | Open the gripper and switch it off |

## Testing alone
- Vision side: run the detector with `--dry-run` (no Arduino: it prints the command and fakes BUSY/DONE/READY).
- Arm side: open the Arduino serial monitor at 115200, "Newline" line ending, type `R`, `G`, `B`.
