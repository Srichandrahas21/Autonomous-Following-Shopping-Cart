# Diagnostics

The laptop prints a `CART` line every half second and whenever the state changes. It also writes every telemetry message to a CSV in `logs/`. To choose the file name:

```bash
python cart.py --log logs/my_test.csv
```

An existing file with that name is overwritten. When reporting a problem, include 10 to 20 `CART` lines from around the moment it happened, plus what the cart was doing.

## Fields in a CART line

| Field | Meaning |
|---|---|
| `host` | Laptop state |
| `esp` | ESP32 mode and reason |
| `x`, `steer` | Offset from the camera, and after filtering |
| `range raw/filter` | Latest and smoothed distance, −1 if invalid |
| `speed`, `goal`, `PWM` | Measured speed, target speed and output, left/right |
| `age` | Time since the laptop received the frame |
| `telemetry_age` | Time since the last ESP32 message |
| `tx`, `ack` | Last command sent, and last one the ESP32 read |
| `bad_enc` | Invalid encoder transitions, left/right |
| `conf`, `ids` | Confidence for the selected person, and all visible IDs |
| `recovery` | Time spent in the brief slowdown for a missed detection |
| `turn`, `progress_idle` | Turn duration, and time without turning progress |
| `assist`, `wait` | Breakaway help state and timers |

## Laptop states

| State | Meaning |
|---|---|
| DISARMED | Waiting for a selection or F |
| ARMED | Following |
| RECOVERING | Person just missed, slowing for up to 150 ms |
| HOLD | Stopped for late frames, resumes on its own |
| PAUSED | Press F to resume with the same person |
| LOST | Press R, reselect, then F |

## ESP32 reasons

**Moving**

| Reason | Meaning |
|---|---|
| FOLLOW | Speed set by distance |
| FAR_CATCHUP | Full speed; starts at 1.60 m, ends at 1.50 m |
| TURN_PRIORITY | Tight turn, forward speed reduced |
| TURN_BRIEF_NO_ECHO | Turning slowly without a distance reading |
| RECENTER_BLEND | Turn finished, collecting new distance readings |
| SENSOR_GRACE | Brief bad echo, speed cannot increase |
| TRACKING_BRAKE | Slowing after a missed detection |
| BREAKAWAY_BOOST, BREAKAWAY_RECOVERED | Starting push, and the wheel responding |
| TURN_NUDGE, TURN_NUDGE_RELEASE, TURN_NUDGE_DONE, TURN_NUDGE_CANCELLED | Push during a stuck turn |

**Stopped, recovers without a reset**

| Reason | Meaning |
|---|---|
| DISTANCE_HOLD | Too close, or confirming clear space before starting |
| SENSOR_HOLD | No trusted distance for 250 ms |
| RANGE_SETTLING | Waiting for steady distance readings |
| TURN_RANGE_WAIT | No distance reading for 700 ms while turning |
| TURN_NO_PROGRESS | Wheels show no turning for 3 s; recenter to release |
| TURN_TIMEOUT | Turn lasted 15 s; recenter to release |
| TURN_NUDGE_NO_PROGRESS | Nudge did not help; recenter to release |
| TRACKING_HOLD | Missed-detection slowdown ran out |
| REMOTE_STOP | The laptop asked for a stop |

**Faults, need R**

| Reason | Meaning |
|---|---|
| COMMAND_TIMEOUT, STALE_COMMAND, WIFI_LOST | Communication problem |
| STALL_OR_ENCODER_LOSS | Wheel driven but not turning |
| ENCODER_DIRECTION | Wheel turning the wrong way |
| ENCODER_NOISE, ENCODER_IMPLAUSIBLE | Bad encoder signal |
| BREAKAWAY_FAILED | Starting push did not move the wheel |
| CONTROL_OVERRUN | Control loop ran late |
| IP_CONFIG | ESP32 could not set its fixed address at startup |

`CALIBRATION_REQUIRED` is not a fault. It means `CALIBRATION_VERIFIED` is still false in `Config.h`.

Find the cause of a fault before resetting it.
