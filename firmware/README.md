# Line Maze Robot firmware

Firmware for the Hawkridge line maze robot: ESP32-S3-DevKitC-1, an eight-channel analog reflectance sensor bar
(QTR-8A type), a TB6612FNG motor driver, two 6 V N20 gearmotors, a start and a mode button and a 2S battery divider.
Written by Hawkridge from `docs/firmware-spec.md`. Only the Espressif Arduino core is needed (no extra libraries).
MIT licence (`LICENSE`).

The firmware is compile- and unit-tested and simulated; it has not yet run on a built robot.

## Files

| Path | What it is |
|---|---|
| `line_maze/line_maze.ino` | pins, ADC, PWM, NVS, Wi-Fi access point and web server; maps inputs and outputs only |
| `line_maze/maze_logic.h` | all behaviour: states, calibration, line position, PID, junctions, left-hand rule, path shortening, duty cap, battery checks, console and web commands |
| `line_maze/web_page.h` | the tuning page served at http://192.168.4.1/ (one HTML file, no internet needed) |
| `line_maze/config.h` | every constant and the tuning defaults (speeds, gains, times, motor and bar direction fixes) |
| `line_maze/pins.h` | ESP32-S3 pin map (same as `docs/wiring.svg`) |
| `host-tests/` | native unit tests with a 2-D maze simulator (`make -C firmware/host-tests`) and `mutate.sh` |
| `wokwi/` | Wokwi simulation (`diagram.json`, `wokwi.toml`) |
| `.github/workflows/firmware.yml` | CI: host tests, sanitizers, mutation check, compile for the ESP32-S3 |

## Build and flash

Battery switch off, USB cable in the board's **UART** port (not the one marked USB).

```
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32@3.3.13
arduino-cli compile --fqbn esp32:esp32:esp32s3 firmware/line_maze
arduino-cli upload -p <port> --fqbn esp32:esp32:esp32s3 firmware/line_maze
```

Arduino IDE: add the URL above under Preferences > Additional boards manager URLs, install "esp32 by Espressif
Systems" 3.3.13, open `line_maze/line_maze.ino`, choose Tools > Board > esp32 > "ESP32S3 Dev Module", keep the default
settings (USB CDC On Boot: Disabled) and upload. Serial monitor: 115200 baud, newline. The port is a CP210x or CH343
USB-UART chip (`/dev/ttyUSB0`, `/dev/ttyACM0` or a COM port).

## Behaviour in short

- At power-on the driver is disabled (STBY low), the motors are off and the IR LEDs of the bar are off. The RGB LED
  breathes in the mode colour: LINE blue, LEARN yellow, RUN green (RUN blinks green when no path is stored).
- START short press: white blink for 1 s after the release, then the run starts. START held 2 s and released:
  calibration (purple): the robot spins left and right over the line for 1.6 s.
- MODE short press in idle: next mode. Modes and tuning values are kept after `save`.
- LINE follows a line with a PID controller and searches (orange) when it loses it. LEARN explores a maze with the
  left-hand rule, shortens the path at every junction and stores it at the goal square (green/white). RUN drives the
  stored path.
- Any START press while it counts down or runs stops it at once (red; brake 50 ms, then the driver is disabled).
  Another press returns to idle. Red blinking: lost the line, or the maze did not match the stored path.
- Motor PWM is capped to a 6 V average from the measured battery voltage. Below 6.6 V at power-on, or below 6.4 V for
  2 s, the robot stops for good (red, fast blink) until it is switched off and the pack charged. With USB only (no
  battery) the console works but the motors are refused.
- A run stops after 5 minutes, 200 junctions or a path longer than 64 letters. A 1 s watchdog resets a hung board;
  it restarts in idle.

## Wi-Fi and the tuning page

The robot has no default Wi-Fi password, so the access point is off until you set one on the console:
`wifi <password>` (8-63 characters). The board then prints `wifi access point LineMaze-XXXX`. Join that network with
your phone and open http://192.168.4.1/. The page shows state, battery, calibration, the eight sensor values and the
line position, and has STOP, mode, start, calibrate, test drive and every tuning value with Save. STOP also returns a
stopped robot to idle. Start, calibrate, drive and settings are accepted only in idle. `wifi off` turns it off again.

## Console (UART port, 115200 baud, newline, max 72 characters)

| Command | Reply |
|---|---|
| `help` | command list |
| `status` | `state=IDLE mode=line vbat=7.40 duty_max=829 path=SRL reason=-` |
| `sensors` | `raw=<8 x mV> norm=<8 x 0..1000> pos=<0..7000 or -1>` |
| `cal` | `OK`, then `cal min=... max=...` or `ERR cal` |
| `mode line\|learn\|run` | `OK` |
| `start` / `stop` | `OK` (`ERR cal`, `ERR path`, `ERR vbat` when it cannot start) |
| `drive <l> <r> <ms>` | idle only; l, r -100..100 %, ms 1..1000; `OK` / `ERR range` |
| `set <name> <value>` / `get` | tuning values: `kp ki kd i_max line_pct maze_pct inch_pct turn_pct inch_speed_mm_s` |
| `save` | stores mode and tuning values |
| `path` / `path clear` | the learned path / clears it |
| `wifi <password>` / `wifi off` | `OK` / `ERR len`; the password is never printed |

Only `help`, `status`, `sensors`, `get`, `path` and `stop` work while the robot is not idle (`ERR busy` otherwise).

## Tests

```
make -C firmware/host-tests                        # 1349 checks, uses docs/test-maze.json
bash firmware/host-tests/mutate.sh /tmp/maze-mut   # 33 seeded bugs, all must fail the tests
```

The tests drive the state machine through a 2-D simulation of the test maze (tape rectangles, differential-drive
kinematics, the eight bar channels): LEARN must record `LSBLBLLLBSL` and store `SRL`, RUN must reach the goal through
the eight expected nodes, and wrong paths must end in `LOST path mismatch`.

## Simulation

Open `firmware/wokwi/` with Wokwi for VS Code after compiling with `--output-dir firmware/build`. The diagram has the
ESP32-S3-DevKitC-1 (with its own RGB LED), eight slide potentiometers standing in for the bar outputs, a knob for the
battery divider (534 = 7.4 V), the two buttons and LEDs on STBY, PWMA/PWMB, the four direction pins and LEDON. Wokwi
has no TB6612FNG, no DC gearmotor and no reflectance array part, so the driver and motors are shown by LEDs and the
sensors by sliders.
