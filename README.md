# Smart Following Cart

A small cart that follows one chosen person indoors. An ESP32-CAM streams video to a laptop, the laptop tracks the person you select, and an ESP32 on the cart drives two encoder motors to keep up and stops when it gets too close.

Built for IECE 442 at the University at Albany, Fall 2026.

![Cart from the side: plywood tray, rear drive wheels, front caster, camera mast](docs/images/side.jpg)

## How it works

```mermaid
flowchart LR
  CAM[ESP32-CAM<br/>on the mast] -- MJPEG over Wi-Fi --> PC[Laptop<br/>YOLO11n + BoT-SORT]
  PC -- UDP: horizontal offset --> ESP[Main ESP32<br/>50 Hz control loop]
  ESP -- UDP: telemetry --> PC
  US[HC-SR04<br/>ultrasonic] --> ESP
  ENC[Wheel encoders] --> ESP
  ESP -- PWM + direction --> DRV[Cytron MDD10A]
  DRV --> M[Left and right motors]
```

**The laptop decides who to follow.** It detects people, gives each one an ID, and sends only how far the selected person is from the center of the image. It never sends motor speeds.

**The cart decides how to move.** The ESP32 combines that offset with its own distance and wheel-speed readings, so distance stops, ramps and fault checks keep working if the laptop or Wi-Fi drops out.

### Speed

Forward speed depends on the distance to whatever is in front of the ultrasonic sensor. These are the requested speeds when the person is centered:

| Distance | Requested speed |
|---|---|
| 0.50 m or less | Motor drive off |
| 0.55 m | 0.31 m/s (0.7 mph) |
| 0.75 m | 0.45 m/s (1.0 mph) |
| 1.00 m | 0.54 m/s (1.2 mph) |
| 1.25 m | 0.67 m/s (1.5 mph) |
| 1.60 m or more | 0.894 m/s (2.0 mph) |

A separate clearance limit can lower these, mainly under about 0.9 m. After a close stop, the cart restarts once it has three good readings above 0.55 m.

### Steering

Small offsets make a gentle arc with both wheels turning. Beyond 40% of the half-image width the cart switches to a tighter turn, and returns to normal driving under 20%. Each wheel has its own feedforward + PI speed controller.

### What makes it stop

| Condition | Response |
|---|---|
| Object at 0.50 m or closer | Drive off at once, restarts automatically |
| Person briefly not detected | Slows for up to 150 ms, then stops |
| Late video frames | Stops, resumes after three fresh matching frames |
| Person missing for 2 s | Stops, needs a new selection |
| No ultrasonic echo for 250 ms while driving straight | Stops, resumes after three consistent readings |
| Lost Wi-Fi, stale commands, or no commands for 500 ms | Fault, needs a reset |
| Stalled wheel, reversed or noisy encoder | Fault, needs a reset |

## Hardware

| Part | Used for |
|---|---|
| DOIT ESP32 DevKit V1 | Motor control, sensors, UDP |
| ESP32-CAM with MB adapter | Video and the Wi-Fi network |
| 2 × DFRobot FIT0186 | 12 V gearmotors with quadrature encoders |
| Cytron MDD10A | Dual motor driver |
| HC-SR04 | Forward distance |
| SN74LVC245AN | 5 V to 3.3 V level shifting |
| DFRobot DFR1015 | 5 V buck converter |
| 3S LiPo, 11.1 V, 5200 mAh | Power, through a 10 A fuse and a switch |

Plywood frame, 3.25 in (82.55 mm) drive wheels, 20 in (508 mm) apart.

| | |
|---|---|
| ![Electronics tray](docs/images/electronics.jpg) | ![Front view with camera and ultrasonic sensor on the mast](docs/images/front.jpg) |

Pin-by-pin connections are in [docs/WIRING.md](docs/WIRING.md). The schematic is [hardware/SmartCart_AsBuilt.pdf](hardware/SmartCart_AsBuilt.pdf); it still labels the main fuse 5 A, but the fuse installed is 10 A.

## Repository layout

```text
firmware/SmartCartController/   Arduino sketch for the main ESP32
  Config.h                      Pins, geometry, speeds, limits: tune here
  Control.h                     Following, steering and wheel control
  SmartCartController.ino       Interrupts, Wi-Fi, UDP, main loop
laptop/
  cart.py                       Video, tracking, window, test modes
  protocol.py                   UDP link, state machine, CSV logging
hardware/                       Schematic (PDF) and frame (Autodesk Inventor)
docs/                           Wiring, protocol, calibration, diagnostics
```

The firmware and laptop code are a matched pair (protocol `SC6`). Update them together.

## Setup

**Firmware**

1. In the Arduino IDE, install the Arduino-ESP32 **3.x** boards package.
2. Open `firmware/SmartCartController/SmartCartController.ino`. No extra libraries are needed.
3. Turn the battery switch off and disconnect the buck converter from the ESP32's VIN, then upload over USB. Never power the board from both at once.

The ESP32-CAM runs its own streaming firmware, which is not part of this repository. The code expects it to create an open Wi-Fi network called `ESP32-CAM-MB` and stream from `http://192.168.4.1:81/stream`.

**Laptop** (Python 3.10 or newer)

```bash
cd laptop
python -m pip install -r requirements.txt
```

Download [`yolo11n.pt`](https://docs.ultralytics.com/models/yolo11/) into `laptop/`. Do both steps while online, because the cart's Wi-Fi has no internet.

## Running it

Join the `ESP32-CAM-MB` network and close any browser tab showing the camera. If the cart is new or has been rewired, do the checks in [docs/CALIBRATION.md](docs/CALIBRATION.md) with the wheels off the floor first.

```bash
python cart.py --sensor-test    # live distance readings, motors stay off
python cart.py --encoder-test   # encoder counts and short lifted-wheel tests
python cart.py                  # follow a person
```

In the video window, type the ID shown on a person, press Enter, then press **F**.

| Key | Action |
|---|---|
| F | Follow or resume |
| D | Slow to a pause, keep the same person |
| Space | Stop now; reselect to move again |
| R | Clear faults and the selection |
| Q | Stop and quit |

Each run saves a CSV in `laptop/logs/`. [docs/DIAGNOSTICS.md](docs/DIAGNOSTICS.md) explains the columns and status messages.

## Design targets

From the design review on November 23, 2026:

| ID | Target |
|---|---|
| FR1 | Follow only the selected person until a new selection is made |
| FR2 | Follow at 2 ft ± 1 ft |
| FR3 | Pause and resume without losing the selected person |
| FR4 | Stop if tracking, video or communication fails |
| NFR1 | Stop within 1 ft at maximum operating speed |
| NFR2 | Hold the distance for at least 90% of a 60 s test at 1.5 mph, excluding the first 5 s |
| NFR3 | Meet the following and stopping targets with a 2 lb payload on a level indoor floor |
| NFR4 | Run for at least 25 minutes with a 2 lb payload |

The cart has been driven and tested on the floor. Measured results against these targets are not recorded in this repository.

## Limits

- This is a supervised indoor prototype, not a safety-rated system. Keep the power switch within reach.
- One forward ultrasonic sensor cannot see the sides or rear, and cannot tell a person from a shelf.
- The code measures video age from when the laptop receives a frame, so delay inside the camera stream is invisible to it.
- The Wi-Fi network is open and the UDP link has no authentication. Use it only for supervised demos.
- 2 mph is the speed the controller asks for. Actual speed and stopping distance depend on load, floor and battery.

## Team

Srichandrahas Atmakuri, Justin Clarke and Aaraiz Masood
