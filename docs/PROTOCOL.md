# SC6 protocol

The laptop and the main ESP32 exchange newline-terminated ASCII messages over UDP. The ESP32 listens on `192.168.4.20:4210` and replies to the port the laptop sent from. SC6 is not compatible with earlier versions.

## Connecting

The laptop sends `HELLO <session>` once per second, where `session` is a random nonzero 31-bit number. The ESP32 accepts a new session only while the cart is not moving, and replies with telemetry holding its boot ID and a short-lived token (`nonce`). The laptop must send STOP before any motion command is accepted.

## Commands

```text
CMD boot nonce session sequence frame mode epoch offset age_ms
```

| Field | Meaning |
|---|---|
| boot | ESP32 boot ID, changes on every restart |
| nonce | Most recent token from telemetry |
| session | Laptop session number |
| sequence | Strictly increasing command number |
| frame | Camera frame number, for FOLLOW and BRAKE |
| mode | See below |
| epoch | Selection counter, used only on the laptop |
| offset | Person's horizontal position, −1 (left) to +1 (right) |
| age_ms | Time since the laptop received the frame |

| Mode | Meaning |
|---|---|
| 0 | STOP immediately |
| 1 | PAUSE with a smooth slowdown |
| 2 | FOLLOW a new frame |
| 3, 4, 5 | Two-second test: left, right or both wheels, lifted |
| 6 | Keep a running test alive |
| 7 | Reset a fault |
| 8 | BRAKE: brief slowdown while the person is not detected |

### When a command is rejected

- STOP and PAUSE need the right boot ID, session, sender and sequence.
- Every other command also needs a token at most 450 ms old and a frame age of at most 350 ms. If either is too old while the cart is moving, the ESP32 faults with `STALE_COMMAND`.
- FOLLOW needs a new frame number. Repeating a frame cannot keep the cart moving.
- BRAKE must name the last accepted FOLLOW frame. It lasts 150 ms at most, however often it is repeated.
- Reset never clears a fault while a motor is driven. The laptop sends STOP first, waits until telemetry shows zero PWM, then sends reset.
- With no accepted command for 500 ms while moving, the ESP32 faults with `COMMAND_TIMEOUT`.

FOLLOW is sent once per processed frame, BRAKE about every 40 ms, and the rest about every 80 ms.

## Telemetry

Sent every 100 ms and in reply to HELLO, as 26 space-separated fields:

```text
SC6 boot nonce session ack mode reason calibrated distance raw_distance
speedL speedR targetL targetR pwmL pwmR ticksL ticksR errorsL errorsR
offset turn_ms turn_idle_ms boost_waitL boost_waitR assist_state
```

- Distances are in meters, with −1 for an invalid reading. Speeds and targets are in m/s, PWM is 0–255.
- `ack` is the last sequence number read, including rejected commands. Check `mode` and `reason` for the result.
- `ticks` are raw encoder counts, before the sign correction in `Config.h`.
- `errors` counts impossible encoder transitions.
- `offset` is the filtered steering value.

Tokens only prove that a message is recent. They are not authentication.
