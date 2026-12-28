# Calibration and tuning

Every motion setting is in `firmware/SmartCartController/Config.h`. Re-upload the sketch after changing it. The values in the repository are for this cart; measure your own if the motors, wheels or wiring differ.

| Setting | This cart |
|---|---|
| `WHEEL_DIAMETER_M` | 0.08255 (3.25 in) |
| `TRACK_WIDTH_M` | 0.508 (20 in) |
| `COUNTS_PER_REV_L`, `COUNTS_PER_REV_R` | 2800, rounded from a single hand-turned revolution |
| `ENCODER_SIGN_L`, `ENCODER_SIGN_R` | +1, −1 |

**Keep both drive wheels off the floor for steps 1 to 3.** Turn off motor power before touching the wiring.

## 1. Check the encoders by hand

```bash
python cart.py --encoder-test
```

Type `zero`, turn a wheel gently, then type `status`. Only that wheel's count should change, and both should hold still when idle. Climbing invalid transitions point to a wiring or noise problem.

## 2. Measure counts per revolution

Mark a wheel, type `zero`, turn it exactly five times, and divide the change by five. The firmware counts all four quadrature edges, so datasheet figures may use a different convention.

## 3. Check motor direction

Type `lifted` and confirm by typing `LIFTED`. Then run `left`, `right` or `both`. Each test runs for two seconds at `TEST_PWM`.

- The correct wheel must turn, and it must turn forward.
- If the raw count rises, that wheel's encoder sign is +1. If it falls, use −1.
- Encoder sign and motor direction are separate settings. Don't reverse a motor to fix a count.

Enter the measurements in `Config.h` and set `CALIBRATION_VERIFIED=true`. The cart refuses to follow without it.

## 4. Check the distance sensor

```bash
python cart.py --sensor-test
```

Hold a flat target at known distances. The motors stay off in this mode.

## 5. First floor test

Set `COMMISSIONING_LIMIT=true` to cap following at 0.45 m/s, and clear the area. Then check, in order:

1. Following and steering with the wheels still lifted. If steering is mirrored, change `STEER_SIGN`, not the wiring.
2. Space stops the cart, and so does an object closer than 0.50 m.
3. A slow straight walk, a stop, a restart, then wide curves.

Set the cap back to `false` once these work.

## Tuning

- **Feedforward first.** Take two steady speeds on the same wheel: `FF_PER_MPS = (PWM2 − PWM1) / (speed2 − speed1)`. Then set `FF_STATIC` from the intercept.
- **Then `KP`, then `KI`.** Reduce the gains if the speed oscillates.
- **`FOLLOW_DISTANCE_M` and `FOLLOW_SPEED_MPS`** set the distance-to-speed curve.
- **`REACTION_S` and `BRAKE_MPS2`** set the clearance limit. They are assumptions, not measurements. Measure real stopping distance before relaxing them.
- **Don't raise fault thresholds to hide a stall or direction fault.** Check the wiring, encoder signs and friction first.

## Breakaway help

Two short, limited pushes help the cart move from rest. Both need at least 0.80 m of clear space.

- **Breakaway assist** acts on a wheel that has been told to move but has not turned for 120 ms. It lasts up to 180 ms at a maximum PWM of 170. If the wheel still doesn't move, the cart faults.
- **Turn nudge** acts when the wheels are turning but the person stays off-center in the image, which suggests slipping. It drives both wheels for up to 180 ms, at most twice in 8 seconds.

Don't hold a wheel still to test these.
