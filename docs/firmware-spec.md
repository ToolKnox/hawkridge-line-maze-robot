# Line maze robot: firmware specification

Status: design spec for the firmware card. The firmware card writes the code from this file only (no other line
follower or maze code is read). Licence: MIT. Board: ESP32-S3-DevKitC-1 v1.1 (ESP32-S3-WROOM-1, N8R2/N8R8/N16R8 all
fine), FQBN `esp32:esp32:esp32s3` (arduino-cli, Espressif Arduino core `esp32:esp32`; the firmware card pins the
core version in its compile log and in `.github/workflows/firmware.yml`). Libraries: core only (`WiFi`, `WebServer`,
`Preferences`, `esp_task_wdt`, LEDC); the on-board RGB LED uses the core's `rgbLedWrite()`/`neopixelWrite()`.
Sources: docs/sources.md S15 (sensor bar), S17 (board), S17b (ESP32-S3 datasheet), S7/S7a (driver), S3 (motor),
S13/S14 (maze rules).

The robot is autonomous. Wi-Fi is only for tuning and status: the board serves its own page in access-point mode;
nothing needs the internet, a cloud or an app.

## 1. Pin map (single source: `cad/wiring.py`, checked against this table)

| GPIO | Signal | Connects to | Mode |
|---|---|---|---|
| GPIO1 | `LINE1` | sensor bar OUT1 (leftmost, robot's left) | ADC1_CH0, 11 dB attenuation |
| GPIO2 | `LINE2` | sensor bar OUT2 | ADC1_CH1 |
| GPIO4 | `LINE3` | sensor bar OUT3 | ADC1_CH3 |
| GPIO5 | `LINE4` | sensor bar OUT4 | ADC1_CH4 |
| GPIO6 | `LINE5` | sensor bar OUT5 | ADC1_CH5 |
| GPIO7 | `LINE6` | sensor bar OUT6 | ADC1_CH6 |
| GPIO8 | `LINE7` | sensor bar OUT7 | ADC1_CH7 |
| GPIO9 | `LINE8` | sensor bar OUT8 (rightmost) | ADC1_CH8 |
| GPIO10 | `VBAT` | divider 33 k (top, from switched battery) / 10 k (to GND), 100 nF to GND | ADC1_CH9, VBAT = mV x 43 / 10 |
| GPIO18 | `LEDON` | sensor bar LEDON | OUTPUT, LOW at boot (IR LEDs off), HIGH while sensing |
| GPIO21 | `START` | start button, other contact to GND | INPUT_PULLUP, low = pressed |
| GPIO40 | `MODE` | mode button, other contact to GND | INPUT_PULLUP, low = pressed |
| GPIO38 | `RGB` | on-board addressable RGB LED (v1.1; v1.0 boards use GPIO48: constant `RGB_PIN`) | status colour |
| GPIO11 | `AIN1` | driver AIN1 (left motor) | OUTPUT |
| GPIO12 | `AIN2` | driver AIN2 (left motor) | OUTPUT |
| GPIO13 | `PWMA` | driver PWMA (left motor speed) | LEDC 20 kHz, 10 bit |
| GPIO14 | `STBY` | driver STBY | OUTPUT, LOW at boot (driver has a 200 k pull-down, S7a) |
| GPIO15 | `BIN1` | driver BIN1 (right motor) | OUTPUT |
| GPIO16 | `BIN2` | driver BIN2 (right motor) | OUTPUT |
| GPIO17 | `PWMB` | driver PWMB (right motor speed) | LEDC 20 kHz, 10 bit |

Pins avoided on purpose: strapping pins GPIO0, GPIO3, GPIO45, GPIO46 (S17b section 3); GPIO19/20 (native USB);
GPIO35-37 (octal PSRAM on R8 modules, S17); GPIO43/44 (USB-UART console); GPIO47/48 (1.8 V on R8V/R16V chips,
S17b note 4). All eight line channels and VBAT are on ADC1, which keeps working while Wi-Fi is on (ADC2 does not).

The bar is the QTR-8A format (S15): output near 0 V over white, towards VCC over black. It runs on 3.3 V with the
two 3.3 V BYPASS pins shorted (S15 section 5). With 11 dB attenuation the ADC reads 0-2900 mV (S17b table 5-5), so a
black reading may clip at full scale; calibration absorbs that. `BAR_REVERSED` (0/1) flips the channel order if
the builder mounts or wires the bar the other way round (first-start step).

Driver: A outputs to the left motor, B outputs to the right motor. Forward for a motor is IN1 = HIGH, IN2 = LOW;
`MOTOR_L_INVERT` / `MOTOR_R_INVERT` flip one side if its wires are swapped. Brake = IN1 = IN2 = HIGH with PWM full;
coast = PWM 0. "Stop" in this spec means brake for `BRAKE_MS`, then coast and `STBY` LOW.

## 2. Safe defaults

- First lines of `setup()`, before Serial, Wi-Fi or ADC: `STBY` LOW, `PWMA`/`PWMB` attached at duty 0, all INx LOW,
  `LEDON` LOW.
- Motors only turn in the running states (section 4) and in the bench `drive` command (IDLE only, max 1000 ms, then
  stop). Every other state forces stop + `STBY` LOW on entry and in every loop.
- Motor voltage cap: N20 motors are 6 V parts (S3) on a 2S pack (6.0-8.4 V). Duty limit
  `duty_max = min(1023, floor(1023 x V_MOTOR_MAX / VBAT))` with `V_MOTOR_MAX = 6.0 V`, recomputed every 100 ms from
  the filtered VBAT. If VBAT reads below 4.0 V (divider/sense fault, or USB only), `duty_max = 0` and running is
  refused with `ERR vbat`.
- Low battery: VBAT < 6.6 V at boot -> `LOW_BATT`. VBAT < 6.4 V for 2 s in any state -> `LOW_BATT` (stop, stays
  until reset). The pack's own protection board is the hard limit; this is the soft one.
- Run limits: a run stops (`STOPPED`, reason `timeout`) after `RUN_MAX_MS = 300000`; a maze run also stops when the
  path would exceed `PATH_MAX = 64` letters (reason `path full`) or after `JUNCTION_MAX = 200` junctions.
- Watchdog: task watchdog on the loop task, 1 s timeout, panic = reset; after a reset the robot is in `IDLE`
  (stopped). No wireless command can start the motors without the robot being in `IDLE` first.
- Stored settings (NVS via `Preferences`): calibration, tuning values, mode, the learned maze path, the Wi-Fi
  password. Writes happen only on `save`, `cal` completion, `wifi` and at the end of a learn run (never in the
  control loop).

## 3. Inputs and timing

- Control loop: fixed period `LOOP_MS = 2` (500 Hz), non-blocking; Wi-Fi/web handling runs between loops and may
  never delay the control step by more than 1 ms (or runs on the other core). No `delay()` outside `setup()`.
- Sensors: all eight channels every loop with `analogReadMilliVolts()` (calibrated). Normalised value per channel
  `n_i = clamp((raw_i - min_i) x 1000 / (max_i - min_i), 0, 1000)`, 0 = white, 1000 = black. A channel is black when
  `n_i >= BLACK_TH (500)`.
- Line position: `pos = sum(n_i x i x 1000) / sum(n_i)` over channels with `n_i >= NOISE_TH (50)`, 0..7000, centre
  3500. No channel above `NOISE_TH` = no line; `pos` then keeps its last value.
- Calibration (`CAL` state): `LEDON` HIGH, spin in place left/right at `CAL_PCT = 35` % in four 400 ms sweeps
  (left, right, right, left) with min/max tracking per channel. Valid when every channel saw
  `max_i - min_i >= CAL_MIN_SPAN (300 mV)`; else `ERR cal` and the old calibration stays. Stored in NVS.
- VBAT: read every 100 ms, exponential filter alpha = 1/8.
- Buttons: debounce 30 ms; a press is a low level held >= 50 ms; long press >= 2000 ms. A held event needs the
  level still low (a released-but-bouncing contact is not "held").
- All timers use `uint32_t` and `now - start >= interval` (correct across the `millis()` wrap).

## 4. States and modes

Modes (chosen in `IDLE` with the MODE button, the console or the web page; stored): `LINE` (follow a line course),
`LEARN` (explore a maze with the left-hand rule and learn the shortest path), `RUN` (drive the learned path).
RGB colour shows the mode in `IDLE`: LINE blue, LEARN yellow, RUN green (RUN with no stored path: green blinking
2 Hz, start refused).

| State | Entry | Motors | RGB | Leaves to |
|---|---|---|---|---|
| `IDLE` | boot, short press in `STOPPED`/`GOAL` | off, STBY LOW | mode colour, 1 Hz breathing | START short -> `COUNTDOWN`; START long -> `CAL`; MODE short -> next mode; VBAT low -> `LOW_BATT` |
| `CAL` | START long press, `cal` command | spin sweeps (section 3) | purple | done -> `IDLE` |
| `COUNTDOWN` | START released in `IDLE` | off | white blink 4 Hz | `COUNTDOWN_MS = 1000` after the release -> `FOLLOW` (LINE) / `M_FOLLOW` (LEARN, RUN); START -> `STOPPED` |
| `FOLLOW` | LINE mode start | PID (section 5) | mode colour solid | no line for `LOST_MS = 150` -> `SEARCH`; START/`stop` -> `STOPPED` |
| `SEARCH` | line lost in `FOLLOW` | spin towards the side the line was last seen (`pos < 3500` = left) at `TURN_PCT` | orange | line in the middle 4 channels -> `FOLLOW`; `SEARCH_MS = 1500` -> `LOST` |
| `M_FOLLOW` | maze start, end of a turn | PID at `MAZE_PCT` | mode colour solid | branch seen (section 6) -> `INCH`; dead end (no line for `DEADEND_CONFIRM = 3` loops while centred) -> `TURN` with `B` |
| `INCH` | branch seen | straight, both at `INCH_PCT`, no PID | cyan | after `INCH_MS` -> decide (section 6): `GOAL` or `TURN` (or straight on to `M_FOLLOW`) |
| `TURN` | decision L, R or B | spin in place at `TURN_PCT` (L: left back / right forward) | cyan | line found in channel 4 or 5 after it was first lost (at least `TURN_MIN_MS = 120`) -> `M_FOLLOW`; `TURN_MS_MAX = 1500` -> `LOST` |
| `GOAL` | goal seen | stop | green/white blink | short press -> `IDLE` (LEARN: path saved first) |
| `STOPPED` | START press while running, `stop`, run limit | stop | red solid | short press -> `IDLE` |
| `LOST` | search/turn timeout | stop | red blink 2 Hz | short press -> `IDLE` |
| `LOW_BATT` | section 2 | stop | red blink 8 Hz | none (switch off, charge) |

Priority inside one loop: stop request (button, console, web) > low battery > run limits > state logic.
A stop request acts as soon as the press is recognised (debounced, held >= 50 ms), not on release; that press is
used up.

## 5. Line following (PID) and motor mixing

`err = pos - 3500` (counts). `corr = KP x err + KI x integ + KD x (err - err_prev)`, in % of `duty_max`;
`integ` sums `err x LOOP_MS / 1000` and is clamped to +-`I_MAX` (`KI = 0` by default). `left = base + corr`,
`right = base - corr`, each clamped to -100..100 %, `base = LINE_PCT` (LINE) or `MAZE_PCT` (maze). Defaults
(starting values, the builder tunes them on the web page): `KP = 0.012`, `KD = 0.15`, `KI = 0.0`, `I_MAX = 2000`,
`LINE_PCT = 45`, `MAZE_PCT = 30`, `INCH_PCT = 30`, `TURN_PCT = 40`.

`drive(left_pct, right_pct)`: sign -> INx, magnitude -> duty = round(|pct| x duty_max / 100). A sign change on one
motor goes through duty 0 for one loop.

## 6. Maze: junction detection, left-hand rule, shortest path

Geometry: the sensor row is `SENSOR_AHEAD_MM = 45` mm ahead of the axle (cad/params.py `SENSOR_Y`). Lines 15-20 mm
wide (S13 3/4 in tape, S14 18 mm) cover two adjacent channels (pitch 9.525 mm).

1. Branch seen (in `M_FOLLOW`): channel 1 black (left branch) or channel 8 black (right branch) on
   `JUNC_CONFIRM = 2` consecutive loops while at least one of channels 4/5 is black. Then `INCH`.
2. `INCH`: drive straight for `INCH_MS = INCH_MM x 1000 / inch_speed_mm_s` with `INCH_MM = 45` (axle over the
   junction) and the builder-measured `inch_speed_mm_s` (default 150; measured with `drive 30 30 1000` in the guide).
   During the inch, OR the left/right flags (channel 1 / 8 black) and count loops with all eight channels black.
3. Decide at the end of the inch: `goal` = all eight black at the end of the inch and for >= 80 % of the inch loops
   (a goal square is >= 76 mm, S13/S14; a crossing line is only 19 mm). Otherwise `straight` = any of channels 3-6
   black. Exits ahead = {L if left flag, S if straight, R if right flag}.
4. LEARN: choose L if available, else S, else R (left-hand rule). Record a letter only when two or more exits were
   available (plain corners are driven but not recorded); a dead end records `B`. After each recorded letter apply
   shortening: while the path ends in `x B y`, replace the three letters by the turn with angle
   `(angle(x) + 180 + angle(y)) mod 360`, S = 0, R = 90, B = 180, L = 270 degrees.
5. RUN: at each junction with two or more exits take the next stored letter; corners are forced. If the letter is
   not available, or the goal comes before the path ends, or the path ends before the goal -> `LOST` with reason
   `path mismatch`.
6. At `GOAL` in LEARN the shortened path is stored in NVS (and shown on the web page and by `path`).

Test vectors: `docs/test-maze.json` (from `cad/test_maze.py`) gives a 5 x 4 node maze with dead ends and one loop.
Expected: LEARN records `LSBLBLLLBSL`, shortened to `SRL`; RUN with `SRL` reaches the goal through 8 nodes. The
explore log lists, node by node, the exits seen and the choice.

## 7. Wi-Fi access point and web page

- AP SSID `LineMaze-XXXX` (last 2 MAC bytes, hex). There is no default password: the AP starts only after the
  builder has set one with the console command `wifi <password>` (8-63 printable ASCII characters, stored in NVS).
  Without a password the robot works with the buttons and the console only. `wifi off` clears the password.
- Page at `http://192.168.4.1/` served from flash (one HTML file with inline JS, no external resources). It shows
  state, mode, VBAT, `duty_max`, the eight normalised sensor values as bars and the line position (polled every
  200 ms), the learned path, and the last stop reason. Controls: mode select, start, stop, calibrate, tuning values
  (section 9 names) with save.
- HTTP API (JSON replies, same rules as the console): `GET /api/status`, `POST /api/cmd` with body
  `start|stop|cal|mode line|mode learn|mode run|save|path clear`, `POST /api/set` with `name=value`.
- `start`, `cal`, `mode`, `set`, `save` are accepted only in `IDLE` (`ERR busy` otherwise); `stop` is accepted in
  every state. A run started from the page keeps running if the phone disconnects (the robot is autonomous); the
  page's stop button and the START button always stop it.

## 8. Serial console (USB-UART port, 115200 baud, newline-terminated, max 72 characters; section 12 item 2)

| Command | Reply |
|---|---|
| `help` | command list |
| `status` | `state=<S> mode=<M> vbat=<V.VV> duty_max=<n> path=<letters> reason=<last stop reason>` |
| `sensors` | `raw=<8 x mV> norm=<8 x 0..1000> pos=<0..7000 or -1>` |
| `cal` | runs the calibration, prints min/max per channel or `ERR cal` |
| `mode line\|learn\|run` | `OK` |
| `start` / `stop` | `OK` |
| `drive <l> <r> <ms>` | IDLE only; l, r integers -100..100, ms 1..1000; runs then stops; `OK` / `ERR range` |
| `set <name> <value>` / `get` | tuning values (section 9), range-checked; `OK` / `ERR range` / `ERR ?` |
| `save` | stores tuning values in NVS |
| `path` / `path clear` | learned path / clears it |
| `wifi <password>` / `wifi off` | `OK` (restarts the AP) / `ERR len` |

Accepted in `IDLE` only, except `help`, `status`, `sensors`, `get`, `path` and `stop` (always). Unknown or over-long
lines: `ERR ?`. The password is never echoed or printed.

## 9. Constants (all in one `config.h`; the starred ones are tuning values settable at run time)

`LOOP_MS 2`, `V_MOTOR_MAX_MV 6000`, `VBAT_LOW_BOOT_MV 6600`, `VBAT_LOW_RUN_MV 6400`, `VBAT_FAULT_MV 4000`,
`VBAT_DIV_NUM 43`, `VBAT_DIV_DEN 10`, `BLACK_TH 500`, `NOISE_TH 50`, `CAL_PCT 35`, `CAL_SWEEP_MS 400`,
`CAL_MIN_SPAN_MV 300`, `COUNTDOWN_MS 1000`, `LOST_MS 150`, `SEARCH_MS 1500`, `DEADEND_CONFIRM 3`, `JUNC_CONFIRM 2`,
`INCH_MM 45`, `TURN_MIN_MS 120`, `TURN_MS_MAX 1500`, `GOAL_FRACTION_PCT 80`, `RUN_MAX_MS 300000`, `PATH_MAX 64`,
`JUNCTION_MAX 200`, `BRAKE_MS 50`, `DEBOUNCE_MS 30`, `PRESS_MIN_MS 50`, `LONG_PRESS_MS 2000`, `LINE_MAX 72` (section 12 items 1-2),
`BENCH_MAX_MS 1000`, `PWM_HZ 20000`, `PWM_BITS 10`, `RGB_PIN 38`, `BAR_REVERSED 0`, `MOTOR_L_INVERT 0`,
`MOTOR_R_INVERT 0`; tuning: `KP* 0.012`, `KI* 0.0`, `KD* 0.15`, `I_MAX* 2000`, `LINE_PCT* 45`, `MAZE_PCT* 30`,
`INCH_PCT* 30`, `TURN_PCT* 40`, `inch_speed_mm_s* 150`.

## 10. Tests the firmware card must provide (host, native, no board)

1. Logic in hardware-free headers (e.g. `maze_logic.h`): sensor normalisation and position, PID and mixing, duty
   cap, debounce, junction classifier, left-hand decision, path shortening, state machine
   `tick(now_ms, inputs) -> outputs`, console parser. The `.ino` only maps pins, ADC, LEDC, Wi-Fi and NVS.
2. Shortening: all 64 `x B y` combinations against the angle rule; `docs/test-maze.json` explore sequence gives
   `LSBLBLLLBSL` -> `SRL`.
3. A host maze simulator driving the state machine through `docs/test-maze.json` with junction events (exits per
   node from the edge list): LEARN reaches the goal recording `LSBLBLLLBSL`, RUN with `SRL` reaches the goal; a
   corrupted path gives `LOST path mismatch`.
4. Junction classifier on synthetic sensor frames: left/right/T/cross/goal/dead end/crossing line vs goal square
   (goal only when >= 80 % of inch frames are all black).
5. Safe defaults: no motor output in `IDLE`, `CAL` only spins, `COUNTDOWN` gives zero duty until release +
   `COUNTDOWN_MS`; stop request in every running state; run limit; `drive` capped at 1000 ms; low battery with the
   2 s filter; duty cap at 6.4 / 7.4 / 8.4 V and refusal below 4.0 V.
6. Parser and web command rules: limits, busy states, over-long lines, negative and out-of-range numbers, password
   length and that the password is never printed.
7. `millis()` wrap: start a run at 0xFFFFF000 and check every timer with `uint32_t`.
8. A mutation script (sed) proving at least 6 seeded bugs make the tests fail (e.g. shortening angle, left-hand
   order, goal fraction, duty cap, stop priority, timer wrap).
9. Compile log for `esp32:esp32:esp32s3` with the pinned core version; Wokwi `diagram.json` + `wokwi.toml`.

## 11. Simulation (Wokwi)

`board-esp32-s3-devkitc-1`, eight slide potentiometers standing in for the bar outputs, one potentiometer for the
VBAT divider, two pushbuttons, LEDs on AIN1/AIN2/BIN1/BIN2/STBY and on PWMA/PWMB. Wokwi has no TB6612FNG, no DC
gearmotor and no reflectance array part; say so in the simulation notes.

## 12. Implementation decisions (2026-12-24)

The firmware in `firmware/` follows sections 1-11 with these decisions and changes. The pin map (section 1) is
unchanged, so `docs/wiring.svg` and the guide table are unchanged.

1. Names: `PATH_MAX` and `LINE_MAX` are `MAZE_PATH_MAX` and `CONSOLE_LINE_MAX` in `config.h`, because the ESP32
   toolchain's `sys/syslimits.h` already defines both (the first compile warned "redefined").
2. Console line limit 72, not 48: `wifi ` plus a 63-character password (section 7) needs 68 characters, so 48 could
   never accept the longest allowed password. Lines over 72 characters get `ERR ?` and are not executed.
3. `drive` is also accepted from the web page (same IDLE-only, -100..100 %, 1..1000 ms rules). Section 9 of the guide
   forbids USB and battery together, so the motor-direction check and the inch-speed measurement must run on the
   battery with the phone. `wifi`, `help` and `sensors` stay console-only (`ERR ?` from the web).
4. `stop` in `STOPPED`, `GOAL` or `LOST` returns to `IDLE` (the web page has no START button). In `LOW_BATT` it does
   nothing.
5. Start refusals: `start` / START press is refused with `ERR vbat` (VBAT < 4.0 V), `ERR cal` (no valid calibration)
   or `ERR path` (RUN without a stored path); a refused button press flashes the LED red for 0.6 s.
6. `CAL` starts on the release of a long press (hand off the robot), discards readings from the first 5 ms (IR LEDs
   settling) and keeps the old calibration on failure. The web status adds `cal` = `none|ok|failed`.
7. Low battery counts only from 4.0 V up: VBAT below 4.0 V (USB only, divider fault) never gives `LOW_BATT`; it sets
   `duty_max = 0`, refuses starts and, in a running state, stops with reason `vbat`.
8. Brake = IN1 = IN2 = HIGH, PWM full, STBY HIGH for `BRAKE_MS`; then PWM 0, INx LOW, STBY LOW.
9. The IR LEDs (`LEDON`) are on in `CAL`, `COUNTDOWN` and the running states, and for 500 ms after a console
   `sensors` or a web status poll in `IDLE`. The `sensors` reply comes 5 ms after the command, once the LEDs settle.
10. In `M_FOLLOW` a line lost while not centred (|pos - 3500| > 1000) for `LOST_MS` gives `LOST` with reason
    `line lost` (section 6 only defines the centred dead end). A junction whose inch ends with no exit at all is
    handled as a dead end. A dead end in RUN, a letter not among the exits, the goal before the path end and the path
    end before the goal all give `LOST path mismatch`.
11. PID: no derivative on the first loop after a reset (FOLLOW/M_FOLLOW entry, end of a turn). `B` turns spin left.
12. Threads: the control step and the console run on core 1 every 2 ms; the access point and web server run in their
    own task on core 0. Both use the robot object under one mutex. NVS writes and AP restarts happen outside the
    control step and only after `save`, `cal`, `wifi`, `path clear` or the LEARN goal.
13. The board prints the access point name (never the password) when the AP starts.
14. Core pinned: Espressif Arduino core `esp32:esp32@3.3.13` (compile log and workflow).
