# Line Maze Robot - Line Follower and Maze Solver

![CAD render of the assembled line maze robot: sensor bar at the front, ESP32-S3 board, battery and motor driver on the printed deck](renders/cover.png)

A small two-wheel robot that follows a black line on a white floor and solves line mazes. In maze mode it explores with the left-hand rule, remembers every turn, shortens the path as it goes and then drives the shortest route straight to the goal square. An ESP32-S3 board reads an eight-channel analog infrared sensor bar and drives two 6 V N20 gearmotors through a TB6612FNG driver. The robot serves its own tuning page over Wi-Fi, so you can set the steering gains and watch the sensors live from your phone. It is 100 x 132 mm and fits a 15 x 15 cm maze cell.

Designed by Hawkridge. The printed parts and firmware are new and have not yet been printed or built; the firmware is compile- and unit-tested and simulated. A Hawkridge original design.

## Install and build guide

The firmware is in `firmware/line_maze/` (written by Hawkridge, MIT licence; `firmware/README.md` lists every command). It compiles for the ESP32-S3 and passes its host unit tests in `firmware/host-tests/` (GitHub Actions runs both on every change), but it has not been run on a physical build yet. The print files (STL, already in print orientation) are in `print-files/`; the CadQuery source of every part is in `cad/` with all dimensions in `cad/params.py`, and STEP files of every part and of the whole robot are in `cad/out/step/`. Paths in the guide below are relative to this repository.

### What to check on your first build

1. Sensor height: the sensor faces must sit about 3 mm above the floor. Check it with a 3 mm drill bit as a gauge
   under the bar. Clone bars vary; a thin washer under the spacer nuts raises the bar.
2. Sensor contrast: after calibration the tuning page (step 11) must show the line clearly (normalised values
   near 1000 over the tape and near 0 over the white board on every channel).
3. Inch distance: measure how far the robot drives in one second at the inch speed (step 11) and enter it, or the
   robot will turn too early or too late at junctions.
4. Wheel fit: the wheel hub must turn freely 1.5 mm away from the gearbox, and the motors must not slide sideways in
   their clamps.
5. Caster: the steel ball must roll freely in its tower; a drop of dry PTFE lubricant helps, oil collects dust.
6. Fit of the rocker switch, the ESP32 header strips in their slots and the heat-set inserts (sizes vary by seller).

### What you need

All parts are in the Bill of Material. In short: an ESP32-S3-DevKitC-1 board, an eight-channel analog reflectance
sensor array (QTR-8A type), a TB6612FNG motor driver, two 6 V N20 gearmotors with 34 x 7 mm wheels, an MP1584EN buck
converter with a 1N5819 diode, a 2S 7.4 V Li-ion pack (SM-2P plug and XH-3P balance lead) with a USB balance
charger, a 2S battery protection board (BMS) with SM-2P and XH-3P plug pairs, a mini rocker switch, two 7 mm push buttons, a 33 k and a 10 k resistor with a 100 nF capacitor, a 3/4 inch steel ball,
ten M3 heat-set inserts, ten M3 x 8 and two M2 x 8 screws with four M2 nuts, and black tape plus white board for the
test maze.

### 1. Print the parts

Settings used for the estimates: PLA, 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 30 % infill, no supports. The
estimates come from the part volumes, not from a slicer; slice the files to get real numbers.

| File | Qty | Orientation | Filament (est.) | Time (est.) |
|---|---|---|---|---|
| chassis.stl | 1 | deck top on the bed (upside down) | 70 g | 2 h |
| sensor-mount.stl | 1 | arms and beam on the bed, legs up | 9 g | 15 min |
| caster-cap.stl | 1 | lip on the bed | 3 g | 5 min |
| motor-clamp.stl | 2 | flat | 1.5 g each | 2 min each |

The STL files are already in print orientation. STEP files of every part and of the whole robot are in this
repository for changes; all dimensions are in `cad/params.py`.

![Exploded view: deck with the electronics, sensor mount and bar, caster, motors and clamps.](renders/exploded.png)

### 2. Set the heat-set inserts

The chassis takes eight inserts from below: two in each motor pedestal lip (four), and one in each caster tower lug
(two). The sensor mount takes four, one pair in the top of each leg. Press them in square and flush with the insert
tip at the temperature your insert maker recommends.

### 3. Mount the motors

Solder two 10 cm leads to each motor first. Turn the chassis upside down. Lay each motor between the two lips of its
pedestal, flat side against the pedestal, with the shaft pointing out to the side. Put a motor clamp over it and
fasten it with two M3 x 8 screws into the lip inserts until the motor no longer slides. Press a wheel onto each
shaft, hub boss towards the motor, until the boss is 1.5 mm from the gearbox (two layers of thick card as a
shim). Support the motor's back end while you press.

![Underside: sensor bar on its mount at the front, motors under their clamps, caster ball at the rear.](renders/detail-underside.png)

### 4. Fit the caster

Drop the steel ball into the caster tower, put the caster cap over it and fasten the cap with two M3 x 8 screws into
the tower inserts. The ball must roll freely and stick out about 2.5 mm below the cap.

### 5. Fit the sensor bar

Short the two 3.3 V BYPASS pins of the bar with a blob of solder or a wire bridge (the bar runs on 3.3 V). Solder
eleven wires or a header strip to the pins along the back edge: VCC, GND, LEDON and OUT1 to OUT8. Do not use the
two mounting holes near the middle of the bar.

Screw the two legs of the sensor mount under the front of the deck with four M3 x 8 screws through the deck into
the leg inserts. At each end of the bar: push an M2 x 8 screw up through the outer mounting hole from the sensor
side, turn an M2 nut onto it on the top of the bar (this nut is the spacer), slide the screw into the slot of the
mount's arm and fasten it with the second M2 nut on top of the arm. The sensors face the floor and the pin row
faces the robot.

![Sensor bar clamp: screw from below, spacer nut, forked arm, top nut.](renders/detail-sensor-bar.png)

### 6. Prepare the deck

Snap the rocker switch into its cut-out (rear right) and fit the two push buttons with their nuts under the deck:
START at the front left hole, MODE at the rear left hole. If your ESP32 board came with loose header strips, solder
the two 22-pin strips on first, pins down (plastic spacer against the underside of the board). Put the ESP32 board on
the deck with its header strips down through the two long slots (USB end to the right). Stick the motor driver in
the rim at the rear left and the buck converter in the rim at the rear right with foam tape, headers or pads up.
Stick the battery protection board (BMS, 41 x 16 mm) with foam tape in the middle of the deck between the battery
stop and the ESP32 board, pads up. Thread the 12 mm strap through the two slots beside the battery place.

![Top deck: ESP32 board in front, battery in the middle, driver and buck at the rear, switch and buttons.](renders/detail-top-deck.png)

### 7. Set the buck converter

Wire the battery leads to the BMS first (step 8, power table, first four rows). Before anything else is connected
to the buck: connect BMS P+ through the switch to the buck input and BMS P- to the buck IN-, switch on and
turn the buck's trimmer until its output reads 5.0 V on the multimeter. Switch off.

### 8. Wire it

Feed the motor leads and the driver wires down through the slot beside the driver. The ESP32 header pins point
down under the deck: plug the Dupont jumpers onto them from below. The wiring diagram:

![Wiring diagram (also in this repository as docs/wiring.svg).](docs/wiring.png)

| ESP32 pin | Goes to |
|---|---|
| GPIO1 | sensor bar OUT1 (leftmost) |
| GPIO2 | sensor bar OUT2 |
| GPIO4 | sensor bar OUT3 |
| GPIO5 | sensor bar OUT4 |
| GPIO6 | sensor bar OUT5 |
| GPIO7 | sensor bar OUT6 |
| GPIO8 | sensor bar OUT7 |
| GPIO9 | sensor bar OUT8 (rightmost) |
| GPIO10 | middle of the 33 k / 10 k divider |
| GPIO18 | sensor bar LEDON |
| GPIO21 | start button (other contact to GND) |
| GPIO40 | mode button (other contact to GND) |
| GPIO11 | driver AIN1 |
| GPIO12 | driver AIN2 |
| GPIO13 | driver PWMA |
| GPIO14 | driver STBY |
| GPIO15 | driver BIN1 |
| GPIO16 | driver BIN2 |
| GPIO17 | driver PWMB |

| Power | Goes to |
|---|---|
| Pack SM-2P plug, through the mating SM-2P lead | BMS B+ (red) and B- (black) |
| Pack XH-3P balance lead, through the mating XH-3P lead | BMS BM (middle wire only) |
| BMS P+ | rocker switch |
| BMS P- | common ground (never wire battery - straight to the robot) |
| Switched battery + | driver VM, buck IN+, top of the 33 k resistor |
| Buck OUT+ | 1N5819 anode; the cathode (banded end) goes to the ESP32 5V pin |
| ESP32 3V3 | sensor bar VCC and driver VCC |
| BMS P-, buck IN- and OUT- | ESP32 GND, driver GND, sensor bar GND, bottom of the 10 k resistor |
| Driver AO1, AO2 | left motor |
| Driver BO1, BO2 | right motor |

On the mating XH-3P lead only the middle wire is used: cut the two outer wires short and cover each end with heat
shrink. Run the BMS P+ and P- wires down through the slot beside the buck converter to the switch and the ground
point under the deck.

The divider is a 33 k resistor from the switched battery + to GPIO10 and a 10 k resistor from GPIO10 to GND, with
the 100 nF capacitor next to the 10 k. Insulate it with heat shrink. Before the first battery start, check with the
multimeter that the switch cuts battery + and that the ESP32 5V pin reads about 4.7 V with the switch on.

### 9. Battery safety

The BMS board is the battery protection: it cuts the power when a cell drops below about 2.9 V, on a short circuit
and on over-current. A pack with its own protection board is preferred as a second layer. The pack plugs into the
BMS through the two mating leads; never solder to the pack. To charge, unplug both pack leads (SM-2P and XH-3P)
from the robot, take the pack out and charge it on the USB balance charger, plugged into the pack's white XH-3P
balance lead, never unattended. Switch the robot off after use. The firmware stops the motors when the pack stays
below 6.4 V for 2 seconds; the BMS is the hard limit. Never plug USB into the ESP32 while the battery switch is on: the board takes power from USB or from its
5V pin, not both.

### 10. Make a test maze

Print or copy the layout in `docs/test-maze.svg` (5 x 4 nodes on a 180 mm grid). Lay two white boards side by side,
mark the grid in pencil and stick 19 mm black tape along the lines, with square corners. The goal is a 100 x 100 mm
solid black square at the line end marked GOAL. Real contests use 15-19 cm grids and 18-19 mm lines; the robot
handles both.

![Test maze layout: start at the bottom, dead ends on both arms, one loop, goal square top right.](docs/test-maze.png)

### 11. Flash and first start

**Flash** with the battery switch off. Never have USB plugged in while the battery switch is on (step 9). Plug a USB
cable into the board's port marked UART. Install the Arduino IDE, add
`https://espressif.github.io/arduino-esp32/package_esp32_index.json` under Preferences > Additional boards manager
URLs and install "esp32 by Espressif Systems" version 3.3.13 in the Boards Manager. Open
`firmware/line_maze/line_maze.ino` from this repository, choose Tools > Board > esp32 > "ESP32S3 Dev Module",
keep the default settings and click Upload. (With arduino-cli: `arduino-cli compile --fqbn esp32:esp32:esp32s3
firmware/line_maze`, then the same with `upload -p <port>`.) The firmware README lists every command. Many
ESP32-S3 boards sold as DevKitC-1 have their RGB LED on GPIO48 instead of GPIO38: if the LED stays dark at the first
start below, set `RGB_PIN 48` in `config.h` and upload again.

**Set the Wi-Fi password.** Open the Serial Monitor at 115200 baud with "Newline". The board prints
`line-maze-robot ready`. Type `status`: on USB alone it shows `vbat=0.00 duty_max=0`, which is right (the motors are
refused without the battery). Type `wifi ` followed by a password of your own, 8 to 63 characters. The board answers
`OK` and `wifi access point LineMaze-XXXX`. There is no default password; without one the Wi-Fi stays off and the
robot still works with its buttons.

**First start on the battery.**

1. Unplug USB. Put the robot on a box so the wheels are off the table, and switch the battery on. The RGB LED
   breathes blue. Fast red blinking means the pack is below 6.6 V: charge it.
2. Join the `LineMaze-XXXX` network with your phone and open http://192.168.4.1/. The battery should read 7.0-8.4 V.
3. Motor direction: in Test drive enter 30, 30, 500 and press Drive. Both wheels must turn forwards. If one turns
   backwards, swap its two wires at the driver (AO1/AO2 or BO1/BO2). Then try 30, -30, 500: the robot would spin to
   the right (left wheel forwards).
4. Calibrate: put the robot on the test maze with the bar across a straight line, press Calibrate on the page (or
   hold START for 2 seconds and let go). It spins left and right for about 1.6 seconds while the LED is purple. The page
   then shows `calibration: ok`. If it shows `failed`, one sensor never saw both the tape and the white board: check
   the bar height (first-build check 1) and try again.
5. Sensor check: slide the robot slowly sideways across the line by hand. The bar under the tape rises on the page
   and the line position runs from near 0 (line under the left end) to near 7000 (right end). If it runs the other
   way, the bar is wired or mounted reversed: set `BAR_REVERSED 1` in `config.h` and upload again.
6. Inch speed: put the robot on the floor next to a ruler, run Test drive 30, 30, 1000 and measure how far it went in
   millimetres. Enter that number as `inch_speed_mm_s` (default 150), press Set and then Save settings. This sets how
   far the robot drives past a junction before it turns.

**First runs.** Press STOP on the page or the START button at any time to stop the robot; press once more to go back
to idle.

1. Line: make a closed loop of tape with gentle bends. Select mode `line` (MODE button or the page), place the robot on
   the line and press START. It blinks white for one second and follows the line. If it weaves from side to side,
   lower `kp` or raise `kd` a little; if it runs off in bends, raise `kp` or lower `line_pct`.
2. Learn: select mode `learn` (yellow), put the robot on the start line of the test maze and press START. It explores
   with the left-hand rule and blinks green and white when it reaches the goal square; the page then shows the path
   (`SRL` on the test maze). Press START to go back to idle.
3. Run: select mode `run` (green) and start again from the start line. The robot drives the short path straight to
   the goal. Red blinking with `path mismatch` means the maze was moved or a junction was misread: run `learn` again.

If the robot turns too early or too late at junctions, measure the inch speed again (step 6). If it misses
junctions on a maze with thinner lines, check the calibration and the bar height first.

## Bill of Material and build guide (PDF)

- **Bill of Material (web page):** [open in the browser](https://toolknox.github.io/hawkridge-line-maze-robot/bill-of-material.html) - click straight through to each part.
- More Hawkridge builds: [browse every project with its parts list](https://toolknox.github.io/?utm_source=github&utm_medium=readme&utm_campaign=line-maze-robot)
- [Bill of Material (PDF)](docs/Line%20Maze%20Robot%20-%20Line%20Follower%20and%20Maze%20Solver%20-%20Bill%20of%20Material.pdf) - every part to buy, with shop links.
- [Build Guide (PDF)](docs/Line%20Maze%20Robot%20-%20Line%20Follower%20and%20Maze%20Solver%20-%20Build%20Guide.pdf)

## Repository contents

- `firmware/` - Hawkridge's own ESP32-S3 Arduino firmware (MIT, `firmware/LICENSE`): the sketch `line_maze/` (`line_maze.ino`, `config.h` with settings, `pins.h` with the pin map, `maze_logic.h` with the line following, maze solving and path shortening, `web_page.h` with the tuning page), host unit tests and a mutation check in `host-tests/`, a Wokwi simulation in `wokwi/` and a README with every command.
- `print-files/` - the 4 print files (STL): chassis, sensor mount, caster cap and motor clamp (print two).
- `cad/` - CadQuery source of every part and the assembly (`params.py` holds every dimension), the geometry check in `checks/`, and the exported STL and STEP files in `out/`.
- `renders/` - CAD renders of the assembled robot.
- `docs/` - this build guide as Markdown and PDF, the Bill of Material PDF, the wiring diagram (SVG and PNG), the test maze (JSON, SVG, PNG), the firmware specification, the design rules, the sources for bought-part dimensions and the list of risks only a real build can show.
- `.github/workflows/firmware.yml` - the firmware check (host tests, sanitizer run, mutation check and ESP32-S3 compile).

## Licence

Designed by Hawkridge. Printed parts, CAD, STL/STEP files, renders and documents: Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0), see `LICENSE.md`. Firmware in `firmware/`: MIT licence (`firmware/LICENSE`).
