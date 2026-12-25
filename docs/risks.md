# Risks: what only a real build can show (design card O2, 2026-12-24)

| Id | Risk | Why it is open | What the guide / firmware does about it |
|---|---|---|---|
| R1 | Sensor height off the 3 mm optimum | Bar parts height (1.5 mm, S15) and M2 nut thickness vary between clones; the spacer nut sets the height | First-build check 1 (3 mm drill gauge); washers under the spacer nuts; `SENSOR_GAP` in `cad/params.py` |
| R2 | Weak black/white contrast at 3.3 V | The bar is calibrated for 5 V; at 3.3 V it needs the BYPASS pins shorted (S15a); clones may lack them or label them differently; the ADC clips black at 2.9 V (S17b) | Calibration refuses a span < 300 mV per channel (`ERR cal`); guide step 5 shorts BYPASS; first-build check 2 |
| R3 | Wheel hub boss and axial motor hold | Boss diameter is scaled from a listing drawing (9 mm assumed); the motor is held only by clamp friction (no end stop: the boss sits where a stop would be) | Boss gap 1.5 mm with a card shim; support the motor end while pressing; first-build check 4 |
| R4 | Junction position without encoders | `INCH` is time-based; real speed varies with battery voltage (duty cap compensates only above 6 V), floor and load | Builder measures `inch_speed_mm_s`; tuning page; first-build check 3 |
| R5 | Caster friction and floor | PLA socket on a steel ball; dust and carpet are not supported; the ball sticks out only about 2.5 mm below the cap | Smooth board floor (step 10); dry PTFE lube; ball size 3/4 in nominal (S16) |
| R6 | ESP32-S3 clone differences | Board length, USB position, RGB pin (GPIO38 v1.1, GPIO48 v1.0) and pre-soldered headers vary; module antenna overhang (6.3 mm) is from a secondary page | Slots have 0.3 mm clearance and run 55.9 mm; `RGB_PIN` constant; pins-up boards just lie across the slots |
| R7 | Dupont plug room under the deck | Plugs and wire bends need about 14 mm under the 2.5 mm spacer; motors are 2 mm from the zone edge (checked keep-out only) | Keep-out box in `geometry_check.py`; 20 cm jumpers route sideways |
| R8 | Battery pack variety and protection | 2S 14500 packs vary (51-55 x 28-37 x 14-19 mm); amazon.com sells no fitting pack that states a protection board (19 searches, 2026-12-25) | Separate 2S BMS row (HX-2S-D01 type, 2.9 V over-discharge, short and over-current cut-off, S20) wired through mating SM-2P + XH-3P leads, pack never soldered; charge with both leads unplugged; strap (no closed bay) |
| R9 | Electrical noise | Motor PWM (20 kHz) and Wi-Fi bursts can disturb the analog bar readings and VBAT | 100 nF on VBAT; firmware filters VBAT; calibration on the real floor; Wi-Fi optional |
| R10 | Traction and tipping | Mass about 240 g, 37 % on the ball (checked CoM 23 mm inside the support triangle); fast spins on smooth board may slip | Default speeds 30-45 %; turn speed tunable |
| R11 | Print estimates | Volume-based, no slicer on the build host | Guide says so; slice for real numbers |
| R12 | KCD11 cut-out | From a secondary source only (S8), as in O1 | File to a snap fit |
| R13 | Power path | Buck 5.0 V through a Schottky gives about 4.7 V at the 5V pin (enough for the board's 3.3 V regulator at Wi-Fi peaks only if the drop stays small); USB and the 5V pin must not power the board together (S17a) | Guide step 8 measures 4.7 V; flash with the battery switch off (step 9, 11) |
| R14 | PID defaults untested | Gains (`KP 0.012`, `KD 0.15`) are starting values from the geometry, not from a run | Tuning page; live sensor bars on the page |
| R15 | Track-maze rules differ | Contests use 15-20 mm lines, 15-19 cm grids, goal squares 76-100 mm, loops; the left-hand rule fails when the goal is inside a loop (CIRC excludes that) | Goal detection needs >= 80 % all-black over the 45 mm inch; README states the left-hand-rule limit |
