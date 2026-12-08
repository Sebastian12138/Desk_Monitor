# Desk Environment Monitor — Design Document

CSE 4607 semester project, Raspberry Pi Pico 2 W (RP2350).
Status: MVP (Milestone 2). Firmware: `desk_monitor.c`. Computer program: `host/monitor.py`.

The device watches the light level and the temperature at a study desk. It raises
an alert only when a problem *lasts* (too dark, too hot, too cold, or a broken
temperature sensor), and it streams every reading to a computer, which logs it to a
CSV file and can change settings with text commands.

---

## 1. Requirements

Each requirement has a number, a measurable target, and how it was checked.
"Verified" means it was seen working on the real board, with a serial log as evidence.

| # | Requirement | Target | Status |
|---|---|---|---|
| R1 | Sample both sensors at a fixed rate | every 100 ms, no drift (`delayed_by_ms` schedule) | Verified indirectly: DATA timestamps stay 500 ± 1 ms apart over minutes |
| R2 | Report to the computer at a fixed rate | one `DATA` line every 500 ms | Verified (logs) |
| R3 | Ignore short problems (dwell) | an alert starts only if a problem lasts ≥ 5 s; a shorter one causes no alert | Verified: brief shading gave PENDING → NORMAL, no alert; dark, hot and sensor faults alerted 5 s after starting |
| R4 | End alerts cleanly | an alert ends only after the problem has been gone for ≥ 3 s | Verified: RECOVERING → `EVENT,clear` 3.0 s later; a reading that came back during RECOVERING returned to ALERT without a new alert |
| R5 | No flicker at a threshold (hysteresis) | "dark" clears only at a lower "clear" level (after calibration: where the LDR resistance is back to 1.5× normal; after `thr N`: N − 300); "hot"/"cold" clear 1 °C inside the limit | Verified with the fixed 300-count band: the red LED shining on the photoresistor no longer toggles the alert. Ratio band: to retest |
| R6 | Visible and audible alert | ALERT: red LED on, buzzer 200 ms in every 1 s. NORMAL: green LED on. PENDING: green blinks at 2 Hz | Verified |
| R7 | Mute | a short button press during an alert silences the buzzer for 60 s; the red LED stays on; the next new alert is heard again | Verified on both builds: during an alert a short press gave `EVENT,mute`, the buzzer stopped and the red LED stayed on |
| R8 | One-button calibration that works in any location | holding the main button 2 s in normal light stores that reading as "normal"; the dark threshold follows from it and the sensitivity level (§4.5). Confirmed by a 400 ms beep and `EVENT,calibrated`. Refused (1 s beep, nothing changed) if the reading is above 3000 | Verified: `light=1559` → `thr=2258` (medium), dark alert 5 s after covering; `cal` at 3101 refused |
| R14 | Settings survive power-off | normal light, sensitivity, thresholds, hot and cold saved in flash 3 s after the last change, loaded at power-up; a missing or damaged record falls back to the defaults | Verified: `hot 28` → `EVENT,saved` → unplug, replug → `status` shows `hot=28`; `defaults` saved the same way |
| R15 | User-adjustable sensitivity without a computer | each press of the second button steps low → medium → high (1/2/3 beeps); "dark" starts at 3× / 2× / 1.5× the normal LDR resistance | Verified: after calibrating at 1762, the levels gave thr 2175 / 2841 / 2464 (high / low / medium), matching the formula; high alerted at a reading of 2375; level and calibration survived a power cycle |
| R9 | Detect a broken temperature sensor | an open or shorted thermistor divider shows `NA` and raises a `sensor` alert | Verified by fault injection: removing the 10 kΩ resistor gave `NA`, then `EVENT,alert,sensor` 5 s later |
| R10 | Safe command handling | every command gets exactly one `ACK` or `ERR`; an invalid value never changes a setting | Verified: `hot abc`, `cold 40`, `thr abc` each gave `ERR` and kept the old value |
| R11 | Communication can never delay the alarm | the core running the alarm never waits on USB; if the output queue is full, lines are dropped and counted | By design (two cores, `queue_try_add`). Normal use shows `dropped=0`. Stress test still to do (§9) |
| R12 | Computer log | every `DATA` line saved to CSV with the computer's clock time | Verified at Milestone 1 |
| R13 | Electrical safety | total GPIO current well under the ~100 mA budget; ADC inputs never above 3.3 V | Calculated: ~14 mA (§4.4); all dividers powered from 3V3(OUT) |

---

## 2. Hardware

| Part | Pin | Circuit |
|---|---|---|
| Photoresistor (LDR) | GP28 / ADC2 | voltage divider with 10 kΩ, powered from 3V3(OUT). Larger reading = darker |
| NTC thermistor, 10 kΩ at 25 °C, B = 3950 | GP27 / ADC1 | voltage divider with 10 kΩ, powered from 3V3(OUT). Larger reading = colder |
| Main button | GP3 | to GND, internal pull-up (pressed = 0) |
| Sensitivity button | GP2 | to GND (physical pin 3 next to it is GND), internal pull-up |
| Red LED | GP15 | 220 Ω → LED → GND |
| Green LED | GP14 | 220 Ω → LED → GND |
| Active buzzer | GP16 | 1 kΩ → S8050 NPN base; buzzer on the collector side |

All pin numbers live in `pins.h`. Each part has its own test program in `tests/`
(`light.c`, `button_leds.c`, `temp.c`, `buzzer.c`), used while wiring and debugging.

---

## 3. Software architecture

### 3.1 Two cores, two queues

The RP2350 has two Cortex-M33 cores. The firmware gives each core one job:

```mermaid
flowchart LR
    subgraph HW_IN[Inputs]
        LDR[Photoresistor GP28]
        NTC[Thermistor GP27]
        BTN[Button GP3]
    end
    subgraph C0[Core 0 - real-time job]
        S[Sample ADC every 100 ms] --> F[Moving average, 8 samples]
        F --> P[Problems with hysteresis]
        P --> SM[Alert state machine]
        B[Debounce, short / long press] --> SM
        AC[apply_command] --> SM
        SM --> OUT[LED and buzzer rules]
    end
    subgraph C1[Core 1 - communication job]
        PR[printf lines to USB]
        RX[Read characters, assemble line] --> PC[parse_command: spelling and range check]
    end
    subgraph HW_OUT[Outputs]
        RED[Red LED GP15]
        GRN[Green LED GP14]
        BZ[Buzzer GP16]
    end
    LDR --> S
    NTC --> S
    BTN --> B
    OUT --> RED
    OUT --> GRN
    OUT --> BZ
    SM -- "out_queue: text lines (DATA, EVENT, ACK)" --> PR
    PC -- "cmd_queue: checked commands" --> AC
    PR <-- USB serial --> PCHOST[Computer: monitor.py, CSV log]
    PCHOST --> RX
```

| | Core 0 | Core 1 |
|---|---|---|
| Job | button, sensors, filter, state machine, LEDs, buzzer | USB text out (`printf`) and in (`getchar`) |
| Owns | every setting and every state variable | the command line buffer |
| Talks through | adds to `out_queue`, removes from `cmd_queue` | removes from `out_queue`, adds to `cmd_queue` |
| May it block? | **never**: `queue_try_add` / `queue_try_remove` only | yes: `printf` waits up to 0.5 s if the computer stops reading |

**Why split it this way.** In the Pico SDK, `printf` over USB waits up to
`PICO_STDIO_USB_STDOUT_TIMEOUT_US` = 500 ms when the computer has the port open but
is not reading. In a single loop that would freeze the button and break the buzzer
pattern for half a second. With the split, only core 1 can be stuck; core 0 keeps
sampling and alerting. If `out_queue` fills up, core 0 drops the line and counts it
(`dropped=` in the `status` reply) instead of waiting.

**Why there are no race conditions.** The cores share no variables. Each variable is
written by exactly one core, and data crosses between cores only through the SDK's
`queue_t`, which protects every add and remove with a hardware spin lock. For
example, only core 0 changes `dark_threshold`: when the user types `thr 2000`, core 1
checks the number and *sends* a command; core 0 makes the change. `problem_text()`
uses a static buffer, which is safe only because just core 0 calls it.

**Checks in two layers.** Core 1 rejects bad spelling and out-of-range numbers with
`ERR` (it needs no settings to do that). Checks that need the current settings, such
as "hot must stay more than 2 °C above cold", run on core 0, because only core 0
knows the settings.

The USB driver itself (TinyUSB) runs from an interrupt on core 0, set up by
`stdio_init_all()`. That interrupt is short and does not wait; all text formatting
that can wait happens on core 1.

### 3.2 Core 0 loop

Core 0 runs a non-blocking super loop (about once per millisecond). Every timer is a
timestamp compared with `time_reached()` or `absolute_time_diff_us()`; nothing calls
`sleep_ms` except the 1 ms pause at the end of the loop.

1. Button: debounce (stable 20 ms), short press, long press (2 s).
2. Commands: apply everything waiting in `cmd_queue`.
3. Every 100 ms: read both ADC channels → moving average → temperature → problems → state machine.
4. Outputs: LED and buzzer rules from the current state.
5. Every 500 ms: send one `DATA` line (after step 4, so it shows the outputs as they are now).

### 3.3 Core 1 loop

1. Print the banner when a terminal opens the port.
2. Print every line waiting in `out_queue`. With no terminal open, `printf` throws the text away, so the queue still empties.
3. Read up to 64 characters, build a line, parse it, and add the command to `cmd_queue`.
4. Pause 1 ms.

---

## 4. Models

### 4.1 Voltage dividers and the ADC

The ADC measures voltage; both sensors change resistance. Each sensor forms a divider
with a fixed 10 kΩ resistor across 3.3 V:

  raw = 4096 · R_sensor / (R_sensor + 10 kΩ)      (12-bit ADC, 0–4095, ~0.8 mV per count)

10 kΩ matches the thermistor at 25 °C, which puts the reading mid-scale where the
divider is most sensitive, and keeps the current to about 0.16 mA (no self-heating).

The ADC has one converter shared by several pins. After switching channels the first
reading can carry charge from the previous channel, so `read_adc()` throws it away and
uses the second reading.

### 4.2 Thermistor (Beta model)

  1/T = 1/T0 + ln(R/R0) / B,   R0 = 10 kΩ, T0 = 298.15 K (25 °C), B = 3950 K

The firmware computes R from the reading (`R = 10k · u / (1 − u)`, u = raw / 4096),
then T from the Beta equation.

Validation: differentiating the model gives a slope of about 46 counts/°C at 25 °C,
falling to about 43 counts/°C near 30 °C (the reading falls as temperature rises).
Warming the thermistor by hand from about 25 °C to 33 °C measured about 44 counts/°C,
which agrees. The absolute value has not yet been checked against a reference
thermometer; resistor tolerance (±1–5 %) can shift it by roughly ±1 °C.

Plausibility limits: a desk is never below −20 °C or above 80 °C. In counts that is
about 460–3740. Anything outside counts as a sensor fault (§8).

### 4.3 Time behaviour

| Element | Model | Effect |
|---|---|---|
| Thermistor | first-order lag, τ ≈ 6 s when warmed by hand (measured); cooling in air is slower | a real temperature step takes about 3τ ≈ 18 s to show fully, on top of the dwell |
| Moving average | 8 samples × 100 ms = 0.8 s window; delay (N − 1)/2 · T ≈ 0.35 s | random noise reduced by about √8 ≈ 2.8× |
| Dwell | 5 s | a light change triggers an alert about 5.1–5.9 s after it happens (average delay + dwell + up to one sample) |

### 4.4 Current budget

| Load | Current | Source |
|---|---|---|
| Red LED | (3.3 − ~2.0 V) / 220 Ω ≈ 6 mA | GPIO |
| Green LED | ≈ 5 mA | GPIO |
| S8050 base | (3.3 − 0.7 V) / 1 kΩ ≈ 2.6 mA | GPIO |
| Two sensor dividers | ≈ 0.2 mA each | 3V3(OUT) |
| Buzzer | tens of mA | 3V3 rail through the transistor, **not** the GPIO |

GPIO total ≈ 14 mA, well under the ~100 mA shared GPIO budget.

### 4.5 Light calibration: why a ratio, not a fixed offset

The instructor pointed out that a product cannot ship with one threshold, because the
right value depends on where the desk is. Calibration answers that ("this light is
normal here"), but the first version set the threshold at *normal + 800 counts*, and
the divider is not linear: the same 800 counts means a different change in light at
different starting points. Converting counts to LDR resistance
(R = 10 kΩ · u / (1 − u), u = raw / 4096):

| Normal reading | R (normal) | +800 threshold | R at threshold | Resistance ratio |
|---|---|---|---|---|
| 800 (bright window) | 2.4 kΩ | 1600 | 6.4 kΩ | 2.6× |
| 1640 (this desk) | 6.7 kΩ | 2440 | 14.7 kΩ | 2.2× |
| 2800 (dim corner) | 21.6 kΩ | 3600 | 72.6 kΩ | 3.4× |
| 3300 (dim room) | 41.5 kΩ | 4000 (cap) | 417 kΩ | 10× |

An LDR's resistance follows roughly R ∝ lux^−γ with γ ≈ 0.5–0.8, so a 2.2× ratio is
about a 3× drop in light, while 3.4× is about a 6× drop: in a dim room the device was
much less sensitive. Calibration therefore now fixes the **ratio**: "dark" starts at
the reading where R = 2 × R_normal, and clears below R = 1.5 × R_normal. Putting
R = k · R0 into the divider equation gives the reading directly:

  u_k = k · u0 / (1 + (k − 1) · u0)      (the 10 kΩ cancels out)

For this desk (1640): threshold 2342, clear 2049, a band of 293 counts, close to the
300 used before. Measured: calibrating at 1559 gave threshold 2258, as the formula predicts. Calibration is refused above 3000 counts (R ≈ 27 kΩ, about 4× this desk's normal
resistance, or roughly 1/8 of its light): the room is already dark, so that light cannot
be the "normal" reference. A hand over the sensor reads about 3400, so calibrating while
shaded is refused. (A first limit of 3500 could not be reached by hand, so it would
never have caught this mistake.)

**Sensitivity levels.** The ratio k is the user's choice, set with the second button
(or `sens`). Each level clears halfway back, so the hysteresis band scales with it:

| Level | Beeps | Dark at | Clear below | This desk (normal 1559): thr / clear |
|---|---|---|---|---|
| low | 1 | 3 × R_normal | 2 × R_normal | 2655 / 2258 |
| medium (default) | 2 | 2 × R_normal | 1.5 × R_normal | 2258 / 1964 |
| high | 3 | 1.5 × R_normal | 1.25 × R_normal | 1964 / 1779 |

So the two buttons split the job: **calibration** answers "what is normal here?" (done
once per location, like taring a kitchen scale), and **sensitivity** answers "how much
darker should count as a problem?" (a personal preference). Neither needs numbers or a
computer. The default normal light is 1800, which with medium gives the old default
threshold of 2500. `thr N` still sets a threshold directly, as an override until the
next calibration or sensitivity change.

**Limitation found in testing.** The device cannot tell a dim room from a hand partly
over the sensor. With the sensor half covered (2888, below the 3000 limit) `cal` was
accepted, giving threshold 3387; afterwards covering the sensor (3100) no longer
alerted. The limit only catches clearly dark calibrations; the user must still
calibrate in their normal light.

This makes the alert mean "much darker than normal **for this spot**". The other
question, "is there enough light to read?" (guidelines: about 300–500 lux), needs
absolute units. That would need the LDR calibrated in lux (for example against a phone
light-meter app at a few levels, fitting γ) or a digital lux sensor; it is planned
future work, not part of the MVP.

---

## 5. Alert state machine

```mermaid
stateDiagram-v2
    [*] --> NORMAL
    NORMAL --> PENDING: problem appears
    PENDING --> NORMAL: problem gone (short blip)
    PENDING --> ALERT: problem lasted 5 s / EVENT,alert
    ALERT --> RECOVERING: problem gone
    RECOVERING --> ALERT: problem back (same alert, no new event)
    RECOVERING --> NORMAL: gone for 3 s / EVENT,clear, un-mute
```

A "problem" is any of `dark`, `hot`, `cold`, `sensor`. Each one switches on at its
threshold and off only past the hysteresis band (R5). The `switch` in
`update_state()` has a `default` case that forces ALERT: if the state variable ever
held an impossible value, the device fails loud rather than silent.

| State | Red LED | Green LED | Buzzer | Short press |
|---|---|---|---|---|
| NORMAL | off | on | off (button beep only) | `EVENT,button` |
| PENDING | off | blinks 2 Hz | off | `EVENT,button` |
| ALERT | on | off | 200 ms per second unless muted | mute 60 s, `EVENT,mute` |
| RECOVERING | on | off | off | mute 60 s, `EVENT,mute` |

The `red on/off` and `green on/off` commands switch the LEDs to manual mode; `auto`
returns them to the rules above. The buzzer always follows the rules.

---

## 6. Message dictionary

### 6.1 Pico → computer (USB CDC serial, the baud-rate setting is ignored; one line each, `\n` ending)

| Line | Fields | When |
|---|---|---|
| `# ...` | banner: program name, DATA column names, command list | each time a terminal opens the port |
| `DATA,ms,light_avg,temp_raw_avg,temp_c,button,red,green,buzzer,state,problems` | `ms`: Pico time since boot (ms, uint32). `light_avg`, `temp_raw_avg`: filtered raw counts 0–4095. `temp_c`: °C with one decimal, or `NA` on a sensor fault. `button`, `red`, `green`, `buzzer`: 0/1. `state`: NORMAL / PENDING / ALERT / RECOVERING. `problems`: `none` or a `+`-joined list of `dark`, `hot`, `cold`, `sensor` | every 500 ms |
| `EVENT,alert,<problems>` | the problems at the moment the alert started | PENDING → ALERT |
| `EVENT,clear` | — | RECOVERING → NORMAL |
| `EVENT,mute` | — | short press during ALERT or RECOVERING |
| `EVENT,button` | — | short press otherwise |
| `EVENT,calibrated,light=<n>,thr=<n>` | the reading used and the new dark threshold | long press (2 s) |
| `EVENT,sensitivity,<low/medium/high>,thr=<n>` | new level and threshold | sensitivity button press |
| `EVENT,cal_rejected,light=<n>` | too dark to calibrate, nothing changed | long press with reading > 3000 |
| `EVENT,saved,ms=<n>` / `EVENT,save_failed,<code>` | settings written to flash, and how long both cores paused (or the error code) | 3 s after the last settings change |
| `ACK <command> ...` | confirms a command and shows the new value | after a valid command |
| `ERR <reason>` | the setting was **not** changed | after an invalid command |

### 6.2 Computer → Pico (one command per line; `\r`, `\n`, or a 0.3 s pause ends it; at most 48 characters; case does not matter)

| Command | Argument | Effect | Reply |
|---|---|---|---|
| `help` | — | print the command list | `# commands: ...`, `ACK help` |
| `status` | — | report state and settings | `ACK status state= problems= light= normal= sens= thr= clear= hot= cold= muted= leds= dropped=` |
| `sens` | `low`, `medium` or `high` | same as the sensitivity button | `ACK sens <level> thr= clear=` or `ERR sens needs low, medium or high` |
| `red` / `green` | `on` or `off` | set the LED, switch LEDs to manual | `ACK red on (manual mode)` |
| `auto` | — | LEDs follow the state machine again | `ACK auto` |
| `beep` | — | 300 ms beep | `ACK beep` |
| `mute` | — | mute the alert buzzer for 60 s | `ACK mute 60s` |
| `cal` | — | same as a long press | `ACK cal light= thr= clear=` or `ERR cal: too dark ...` |
| `thr` | 100–4000 | dark threshold (raw counts); clear level = thr − 300 | `ACK thr <n> clear=<n>` or `ERR thr needs a number 100-4000` |
| `defaults` | — | normal 1800, medium (thr 2500), hot 30, cold 18, and saved | `ACK defaults normal=1800 sens=medium thr=2500 hot=30 cold=18` |
| `hot` | 15–50, and > cold + 2 | hot limit (°C) | `ACK hot <n>` or `ERR ...` |
| `cold` | 0–35, and < hot − 2 | cold limit (°C) | `ACK cold <n>` or `ERR ...` |
| anything else | | | `ERR unknown command '<word>' (type help)` |
| longer than 48 characters | | whole line dropped | `ERR command too long` |
| 8 commands already waiting on core 0 | | command dropped | `ERR busy, try again` |

`thr`, `hot`, `cold`, `cal`, `defaults` and the long press change the settings; they are
saved in flash 3 s after the last change (`EVENT,saved`) and loaded at power-up.

### 6.4 Saved settings record

The last 4 KB flash sector (offset 4 MB − 4 KB; the program ends at about 92 KB) holds
one record: `magic` (`0x44534B32`, "DSK2"), `light_baseline`, `dark_threshold`, `dark_clear`
(uint16), `hot_c`, `cold_c` (int16), `sensitivity` (uint8). Changing the layout changes the
magic number, so a record from an older firmware ("DSK1") is ignored instead of misread. At power-up the record is used only if the magic matches
and every value passes the same range checks as a typed command; otherwise the
defaults are kept. Erased flash reads `0xFF...`, so a new board simply starts with the
defaults.

### 6.3 Between the cores

| Queue | Direction | Item | Size |
|---|---|---|---|
| `out_queue` | core 0 → core 1 | `line_t { char text[192]; }`: one finished line, printed as it is. A longer line ends in `...` instead of being cut silently | 16 items (3 KB) |
| `cmd_queue` | core 1 → core 0 | `command_t { cmd_kind_t kind; long value; }`: `kind` is one of STATUS, RED, GREEN, AUTO, BEEP, MUTE, CAL, THR, HOT, COLD; `value` is 0/1 for LEDs or the number | 8 items |

---

## 7. Timing table

| What | Value | Where it is set | Why this value |
|---|---|---|---|
| Core 0 loop | ~1 ms per pass | `sleep_ms(1)` | fast enough to time the button and buzzer to the millisecond; not yet measured under load (§9) |
| Button debounce | 20 ms stable | `DEBOUNCE_MS` | mechanical bounce lasts a few ms |
| Long press | 2 s | `LONG_PRESS_MS` | hard to trigger by accident |
| Sensor sampling | 100 ms | `SAMPLE_PERIOD_MS` | 8 samples per 0.8 s for the average; light and temperature change slowly |
| Moving average | 8 samples (0.8 s) | `AVG_N` | noise ÷ 2.8 with only ~0.35 s delay |
| DATA report | 500 ms | `REPORT_PERIOD_MS` | readable on screen, small CSV files |
| Dwell | 5 s | `DWELL_MS` | instructor feedback; ignores a hand passing over the sensor |
| Clear wait | 3 s | `CLEAR_MS` | stops the ADC dip during a buzzer beep from ending an alert |
| Alarm pattern | 200 ms on per 1 s | `ms % 1000 < 200` | noticeable but not continuous |
| Feedback beeps | 100 ms (press), 300 ms (`beep`), 400 ms (calibrated), 1 s (refused); 1–3 × 120 ms every 300 ms (sensitivity level) | `beep()`, `beep_count()` | different lengths so the user can tell them apart |
| Mute | 60 s | `MUTE_MS` | time to fix the problem |
| Command end by pause | 300 ms | `CMD_IDLE_MS` | VS Code Serial Monitor sends no line ending by default |
| USB write timeout (core 1) | up to 500 ms | SDK `PICO_STDIO_USB_STDOUT_TIMEOUT_US` | the reason USB is on its own core |
| Save delay | 3 s after the last settings change | `SAVE_DELAY_MS` | several quick changes cost one flash erase |
| Flash save pause | **31 ms measured** (`EVENT,saved,ms=31`, twice), both cores | `flash_safe_execute` | nothing may read flash while it is written; happens only after a settings change. Measured by `EVENT,saved,ms=`. Saving is the last step of the loop: when it ran earlier, one DATA line carried a time from before the pause (41477 instead of ≥ 41500), which showed the pause was at least 23 ms |

---

## 8. Failure plan

| Failure | How it is detected | What the device does | Tested? |
|---|---|---|---|
| Thermistor or its resistor disconnected / shorted | reading < 20 or > 4075 counts, **or** computed temperature outside −20…80 °C | `temp_c = NA`, `sensor` problem → alert after 5 s; hot/cold are not judged | Yes. Finding: with the 10 kΩ removed the reading was 40–170 counts, not 0 (ADC offset plus buzzer noise), and the first version reported 183 °C as "hot". The temperature-range check fixed it |
| Light divider loses one side | reading jumps to near 0 or near 4095 | near 4095 looks dark → alert (safe). Near 0 looks very bright → **not detected yet** | Not yet. Possible fix: a "too bright to be real" limit |
| Buzzer current shifts the ADC by 20–30 counts | seen in logs: readings move in step with the buzzer | 300-count hysteresis and the 3 s RECOVERING wait absorb it | Yes |
| Red LED light reaches the photoresistor | seen in logs: the alert toggled near the threshold | hysteresis; physical fix: point the LED away | Yes |
| Computer stops reading the port | `printf` waits up to 0.5 s | only core 1 waits; core 0 keeps alerting, drops lines when `out_queue` is full and counts them (`dropped=`) | Partly: normal use shows `dropped=0`; stress test pending |
| USB cable unplugged | — | if powered from USB the board turns off; with another power source it keeps alerting locally (text is discarded) | No |
| Invalid or too-long command | `parse_int`, length limit | `ERR`, setting unchanged | Yes (also `default` instead of `defaults` → `ERR unknown command`) |
| Output line longer than the buffer | `vsnprintf` return value | line ends in `...` | Found in testing: after `status` gained fields it was cut at 128 characters (`leds=auto d`). Buffer raised to 192; the full status line now prints |
| Command flood | 64 characters per loop; `cmd_queue` holds 8 | `ERR busy`, other work keeps running | Not yet |
| State variable corrupted | `default` case in the state `switch` | forces ALERT (fails loud) | Not testable without a debugger |
| Loose wire after transport (happened at Milestone 1) | readings stuck or absent; per-part test programs in `tests/` | check wiring before a demo; run the matching test program | Yes (real incident) |
| Board stuck in BOOTSEL (no COM port, an "RP2350" drive appears) | no serial port | no program is running: reflash with picotool | Yes (real incident) |
| Power loss / reset | — | settings reload from flash | Yes (R14) |
| Calibrating while it is dark | reading > 3000 at calibration | refuse: 1 s beep, `EVENT,cal_rejected`, settings unchanged | Yes (`cal` at 3101 refused). A half-covered sensor (2888) is not caught: see §4.5 |
| Saved record missing or damaged | magic number and range checks at power-up | use the defaults | New board: yes (starts with defaults). Damaged record: not tested |
| Flash wear | — | save only 3 s after the last change; a sector lasts ~100,000 erases, so 50 changes a day is over 5 years | By design |
| Power lost during a save | magic or ranges fail at next power-up | defaults | Not tested |
| Firmware hang | — | none yet | Future: hardware watchdog |

---

## 9. Testing

Verified on the board (serial logs kept): R2–R10 and R12 as listed in §1, including
the fault-injection test (R9) and the dual-core build answering `status` with
`dropped=0` and rejecting `hot abc` / `cold 40`.

Still to do before the final review:

1. Stress test the queues: keep the port open without reading (or send commands in a fast loop) and confirm the buzzer pattern stays regular while `dropped=` rises.
2. Measure the core 0 loop time (toggle a spare GPIO, or record the longest pass).
3. Compare `temp_c` with a reference thermometer and record the offset.

---

## 10. Build and run

- Pico SDK 2.3.1, VS Code Raspberry Pi Pico extension, CMake + Ninja. Compiler warnings: `-Wall -Wextra` on our own files (0 warnings).
- Flash: VS Code task **Flash desk_monitor** (`picotool load build/desk_monitor.uf2 -fx`).
- Computer side: `pip install pyserial`, then `python host/monitor.py` (finds the port, logs to `host/logs/*.csv`, forwards typed commands).
