# Wiring

Turn the power off and unplug USB before changing anything.

![Electrical schematic](images/schematic.png)

This is Rev D. Its 5 A fuse label is out of date: the fuse installed is 10 A.

## Power

```text
Battery + → 10 A fuse → switch ─┬→ MDD10A POWER+
                                └→ buck IN+
Battery − ──────────────────────┬→ MDD10A POWER−
                                └→ buck IN−
```

- The buck converter's 5 V output feeds the main ESP32 (VIN), the ESP32-CAM (5V), the HC-SR04 and both encoders.
- All grounds are common: both ESP32 boards, sensor, encoders, level shifter and the driver's control GND.
- Keep battery and motor current off the breadboard.
- **Before plugging in USB**, turn the switch off and disconnect the buck output from VIN. **Before battery use**, unplug USB, then reconnect VIN.
- Don't power the ESP32-CAM's adapter from USB and the 5 V rail at the same time.

If the fuse blows, find the cause before replacing it. Don't fit a larger one.

## Motors

| Connection | Goes to |
|---|---|
| Left motor leads | M1A / M1B |
| Right motor leads | M2A / M2B |
| ESP32 D25 | PWM1 (left) |
| ESP32 D26 | DIR1 (left), forward = LOW |
| ESP32 D27 | PWM2 (right) |
| ESP32 D33 | DIR2 (right), forward = HIGH |
| ESP32 GND | Driver control GND |

PWM1 and PWM2 each have a 10 kΩ pull-down to ground so the motors stay off while the ESP32 boots.

## Level shifter (SN74LVC245AN)

The encoders and the ultrasonic echo are 5 V signals, so they pass through the shifter before reaching the ESP32.

| Shifter pin | Connection |
|---|---|
| 20 (VCC) | ESP32 **3V3**, not 5 V |
| 10 (GND) | Common ground |
| 1 (DIR) | 3V3, for A-to-B |
| 19 (/OE) | D21, plus a 10 kΩ pull-up to 3V3 |
| 7, 8, 9 (unused inputs) | Ground |
| 11, 12, 13 (unused outputs) | Leave unconnected |

Fit a 100 nF ceramic capacitor between pins 20 and 10, close to the chip.

## Encoders

Motor connector pins: 3 = encoder GND, 4 = encoder VCC (5 V), 5 = A, 6 = B. Go by pin number, not wire color.

| Signal | Shifter in | Shifter out | ESP32 |
|---|---|---|---|
| Left A | 2 (A1) | 18 (B1) | D34 |
| Left B | 3 (A2) | 17 (B2) | D35 |
| Right A | 4 (A3) | 16 (B3) | D18 |
| Right B | 5 (A4) | 15 (B4) | D19 |

No external pull-ups were needed on this build. If the counts are noisy, try 10 kΩ from each encoder signal to 5 V on the *input* side of the shifter.

## Ultrasonic sensor (HC-SR04)

| Sensor pin | Goes to |
|---|---|
| VCC | 5 V |
| GND | Common ground |
| TRIG | D23 |
| ECHO | Shifter pin 6 (A5), out on pin 14 (B5) to D32 |

The ESP32-CAM needs only power and ground. It has no signal wire to the main ESP32.
