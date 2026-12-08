# Desk Environment Monitor

A Raspberry Pi Pico 2 W (RP2350) device that watches the light level and temperature
at a study desk. It alerts only when a problem **lasts** (too dark, too hot, too cold,
or a broken temperature sensor), and streams every reading to a computer, which logs
it to CSV and can change settings with text commands.

Semester project for CSE 4607 (embedded systems).

## Features

- **Filtered sensing**: photoresistor and NTC thermistor through voltage dividers, 8-sample moving average, Beta-model temperature in °C.
- **Alert state machine**: NORMAL → PENDING (5 s dwell) → ALERT → RECOVERING (3 s) → NORMAL, with hysteresis so readings near a threshold cannot flicker.
- **Two buttons, no computer needed**:
  - main button: short press mutes the alert for 60 s; a 2 s hold calibrates "this light is normal here";
  - sensitivity button: low / medium / high (1 / 2 / 3 beeps).
- **Location-independent calibration**: "dark" is defined as the photoresistor's resistance rising 3× / 2× / 1.5× above its calibrated value, so each level means the same at any desk.
- **Dual core**: core 0 runs sensing, the state machine and outputs and never waits; core 1 handles USB text. The cores exchange data only through two `queue_t` queues.
- **Settings saved in flash**, checked on load, and restored after power-off.
- **Fault detection**: a disconnected or shorted thermistor is reported as `NA` / `sensor` instead of a wrong temperature.

## Hardware

| Part | Pin |
|---|---|
| Photoresistor + 10 kΩ divider | GP28 (ADC2) |
| NTC 10 kΩ (B = 3950) + 10 kΩ divider | GP27 (ADC1) |
| Main button (to GND) | GP3 |
| Sensitivity button (to GND) | GP2 |
| Red LED + 220 Ω | GP15 |
| Green LED + 220 Ω | GP14 |
| Active buzzer via S8050 NPN (1 kΩ base) | GP16 |

All pins are defined in [`pins.h`](pins.h). The dividers are powered from 3V3(OUT).

## Build and flash

Requirements: Pico SDK 2.3.1 (installed by the VS Code Raspberry Pi Pico extension), CMake, Ninja, picotool.

1. Open this folder in VS Code with the Raspberry Pi Pico extension.
2. Build: **Compile Project** (all sources are built with `-Wall -Wextra`).
3. Flash: run the task **Flash desk_monitor** (`picotool load build/desk_monitor.uf2 -fx`).

The `tests/` folder holds one small program per part (`light`, `button_leds`, `temp`, `buzzer`), used to check the wiring step by step.

## Using it

Open the Pico's serial port (any terminal, or the logger):

```
pip install pyserial
python host/monitor.py        # finds the port, prints everything, logs DATA to host/logs/*.csv
```

The Pico sends a `DATA` line every 500 ms and an `EVENT` line when something happens.
Type `help` for the commands, for example `status`, `cal`, `sens high`, `hot 28`, `mute`, `defaults`.
Every command is answered with `ACK` or `ERR`, and invalid input never changes a setting.

## Documentation

- [`docs/DESIGN.md`](docs/DESIGN.md): requirements, architecture, models, state machine, message dictionary, timing table, failure plan, and test results.

## Repository layout

```
desk_monitor.c    firmware (core 0 and core 1 sections, main)
pins.h            pin assignments
CMakeLists.txt    build (one helper adds each program)
tests/            per-part hardware test programs
host/monitor.py   computer-side logger and command console
docs/             design documentation
```

## AI use

Developed with AI assistance (Claude) for code review, critique and documentation.
Every feature was tested on the hardware, and the test logs drove most design changes
(see the failure plan in `docs/DESIGN.md`).
