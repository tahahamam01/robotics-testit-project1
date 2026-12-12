# Delivery Gripper (Arduino)

A small robotics project: an Arduino Uno carries a payload in a servo gripper and
**releases it when an HC-SR04 ultrasonic sensor detects that it has arrived at
point B**, which means an object or wall closer than 10 cm. Once the path is clear again the
gripper closes and the robot is ready for the next delivery.

## Hardware

| Part | Pin | Arduino Uno |
|---|---|---|
| HC-SR04 | VCC | 5V |
| HC-SR04 | GND | GND |
| HC-SR04 | TRIG | D9 |
| HC-SR04 | ECHO | D10 |
| Servo (gripper) | VCC (red) | 5V |
| Servo (gripper) | GND (brown/black) | GND |
| Servo (gripper) | SIGNAL (orange/yellow) | D6 |
| Status LED | — | on-board LED (D13), no wiring |

> Tip: on real hardware, a servo under load can brown out the Uno's 5V rail.
> If the board resets when the gripper moves, power the servo from a separate
> 5–6 V supply and connect its ground to the Arduino's GND.

## How it behaves

```
            close reading               3 close readings in a row
 CARRYING ───────────────▶ CONFIRMING ───────────────────────────▶ DROPPING
    ▲                          │ far reading                          │ gripper open
    │                          ▼                                      │ for 1 s
    │                       CARRYING                                  ▼
    └──────────── path clear (> 20 cm) for 1.5 s ─────────────── DELIVERED
```

| State | Gripper | LED |
|---|---|---|
| CARRYING | closed (90°) | solid on |
| CONFIRMING | closed | slow blink |
| DROPPING | opening, moving smoothly to 0° | fast blink |
| DELIVERED | open | short heartbeat every 2 s |

Built so that it doesn't misfire:

- **Median filter:** the last 5 readings are filtered, so one bad echo is ignored.
- **Confirmation:** 3 close readings in a row are needed before the payload drops.
- **Hysteresis:** it drops below 10 cm but only re-arms above 20 cm after staying clear for 1.5 s,
  so it doesn't chatter at the threshold.
- **Echo timeout:** a missing echo (nothing in range) returns after 25 ms
  instead of blocking for 1 s, and never counts as "arrived".
- **Non-blocking loop:** no `delay()`, so sensing, servo motion, the LED and serial
  all run together.

All thresholds and angles are constants at the top of the sketch (`ARRIVAL_CM`,
`REARM_CM`, `CONFIRM_READINGS`, `CARRY_ANGLE`, `DROP_ANGLE`, …).

## Serial monitor (9600 baud)

The sketch prints a status line twice a second, plus every state change:

```
[state] CARRYING -> CONFIRMING
[state] CONFIRMING -> DROPPING
state=DROPPING distance=6cm servo=42 deliveries=1
```

Send one character to control it:

| Key | Action |
|---|---|
| `d` | force a drop now |
| `r` | re-arm (close gripper, back to CARRYING) |
| `s` | print status |
| `h` | help |

## Repository layout

```
firmware/delivery_gripper/delivery_gripper.ino   the sketch (source of truth)
untitled-project.json                            simulator project (circuit + embedded sketch)
test/                                            host-side tests with mocked Arduino APIs
tools/sync_project.py                            copies the sketch into the project JSON
.github/workflows/ci.yml                         runs tests and compiles for the Uno
```

## Development

Run the logic tests on your PC (needs only `g++` and `make`):

```bash
make -C test
```

After editing the sketch, update the simulator project so both stay in step:

```bash
python3 tools/sync_project.py
```

Compile for a real board with [arduino-cli](https://arduino.github.io/arduino-cli/):

```bash
arduino-cli compile --fqbn arduino:avr:uno firmware/delivery_gripper
```

Or open `firmware/delivery_gripper/delivery_gripper.ino` in the Arduino IDE and upload it.
