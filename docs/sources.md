# Sources for bought-part dimensions and rules

Hawkridge keeps saved copies of these pages with SHA-256 sums (fetched 2026-12-24). Only
bought parts and rules are taken from these; every printed part, the firmware spec and the test maze are our own.
S-ids shared with O1 keep O1's numbers.

| Id | What we use | Source (page) | File, sha256 (first 12) |
|---|---|---|---|
| S3 | N20-format gearmotor: 12 x 10 mm section, gearbox 9 mm, motor 15.4 mm, OL max 25.6 mm, shaft 3 mm D x 10 mm, rear boss 5 mm; 6 V windings | Pololu Micro Metal Gearmotors datasheet rev 6.2, https://www.pololu.com/file/0J1487/pololu-micro-metal-gearmotors.pdf (p. 7 drawing) | pololu-micro-metal-gearmotors.pdf, fb949beb58a9 |
| S7 | TB6612FNG carrier 0.60 x 0.80 in, 4.5-13.5 V motor supply, 1 A continuous per channel | Pololu product 713 specs, https://www.pololu.com/product/713/specs | pololu-tb6612-carrier.html, 71bed2165f36 |
| S7a | TB6612FNG: STBY low = standby with internal 200 k pull-down; VCC 2.7-5.5 V; PWM up to 100 kHz | Toshiba TB6612FNG datasheet, https://www.pololu.com/file/0J86/TB6612FNG.pdf (p. 2-4) | TB6612FNG.pdf, 792552cb4fbd |
| S8 | KCD11 mini rocker: cut-out 9-9.1 x 13.7-14 mm (secondary source, see O1 risk R6) | GrabCAD model page summary, https://grabcad.com/library/rocker-switch-kcd1-11-2pin-15mm-x-10-5mm-1 | kcd1-11-grabcad.html, 8db1e0630a3e |
| S9 | PBS-110 momentary push button, 7 mm mounting hole | ElectroPeak PBS-110 page, https://electropeak.com/pbs-110-momentary-push-button-7mm-pack-of-5 | pbs110-electropeak.html, 3b221782defa |
| S10 | ISO 273 clearance holes M2 2.4, M3 3.4 (medium) | kernelCAD ISO 273 chart, https://kernelcad.com/blog/metric-clearance-holes/ | iso273-kernelcad.html, 42f10bec1159 |
| S11 | M3 heat-set insert pilot hole 4.0 mm | CNC Kitchen, https://www.cnckitchen.com/blog/are-our-heat-set-insert-datasheets-wrong | cnckitchen-insert-holes.html, 0562c87968f9 |
| S12b | 34 x 7 mm N20 wheel, rim 28.6 mm, 2.0 mm hub boss (boss diameter not dimensioned; 9 mm scaled from the drawing, risk R3) | amazon.com B0FY64H84H listing drawing (fetched by the O1 package card) | wheel-34x7-drawing-B0FY64H84H.jpg, 669857e8571f |
| S13 | Line maze: 3/4 in black lines, 7.5 in grid, all turns 90 degrees, at least one loop, start and stop not inside a loop, 3 x 3 in stop square, dead ends end mid-grid | CIRC Line Maze Rules, https://circpeoria.org/circ-line-maze-rules | circ-line-maze-rules.html, c0192206726c |
| S14 | Line maze: 18 mm black lines, 15 x 15 cm grid squares, straight/T/90 degree bend/dead end/home elements, 10 x 10 cm home square | Manitoba Robot Games, Line Maze Autonomous rules, https://mbrobotgames.ca/mrgwp/rules/line-maze-autonomous-lma-rules | mbrobotgames-lma-rules.html, 98642f5ccb9c |
| S15 | QTR-8A-format bar: 74.9 x 12.7 mm, PCB 1.57 mm, parts 1.5 mm on the sensor side, 8 sensors at 9.525 mm pitch (4.1 mm from the ends, 2.8 mm from the front edge), four 2.18 mm holes 2.5 mm from the back edge (outer pair 2.5 mm from the ends, 69.9 mm apart), pin holes 1.02 mm along the back edge from 6.99 mm to 69.18 mm | Pololu QTR-8x dimension diagram, https://www.pololu.com/file/0J1288/qtr-8x-reflectance-sensor-array-dimensions.pdf | qtr-8x-dimensions.pdf, 37b83d1fcbaa |
| S15a | QTR-8A: 3.3-5 V, 100 mA, optimal sensing distance 3 mm (max 6 mm), output near 0 V over white and towards VCC over black, 3.3 V BYPASS pins, LEDON pin (pulled high) | Pololu QTR-8A/8RC user's guide, https://www.pololu.com/docs/pdf/0J12/qtr-8x.pdf (sections 1, 3, 5) | qtr-8x-users-guide.pdf, d48305a5464b |
| S16 | Steel ball 3/4 in = 19.05 mm nominal (standard ball size; no file) | nominal size, no source document (risk R5) | - |
| S17 | ESP32-S3-DevKitC-1 v1.1: PCB 62.74 x 25.40 mm, header rows 1.27 mm in from the long edges, 2.54 mm pitch, last pin 8.00 mm from the USB end, 2 x 22 pins, no mounting holes | Espressif dimension drawing, https://dl.espressif.com/dl/schematics/esp_idf/DXF_ESP32-S3-DevKitC-1_V1.1_20220429.pdf ; PCB layout https://dl.espressif.com/dl/schematics/PCB_ESP32-S3-DevKitC-1_V1.1_20220429.pdf | esp32-s3-devkitc-1-v1.1-dims.pdf, 9d092400db6f ; esp32-s3-devkitc-1-v1.1-pcb.pdf, 3f67160841a5 |
| S17a | DevKitC-1 v1.1: RGB LED on GPIO38; GPIO35-37 used by octal flash/PSRAM; power by USB, 5V pin or 3V3 pin are mutually exclusive; header pin tables J1/J3 | Espressif user guide v1.1, https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s3/esp32-s3-devkitc-1/user_guide_v1.1.html | esp32-s3-devkitc-1-user-guide-v1.1.html, 6f286cda1e32 |
| S17b | ESP32-S3: strapping pins GPIO0/3/45/46; ADC1_CH0..CH9 = GPIO1..GPIO10; GPIO47/48 at 1.8 V on R8V/R16V chips (note 4); ADC atten 3 range 0-2900 mV (table 5-5) | Espressif ESP32-S3 datasheet, https://www.espressif.com/sites/default/files/documentation/esp32-s3_datasheet_en.pdf | esp32-s3-datasheet.pdf, 2d5a7cb7fd55 |
| S18 | MP1584EN buck module: 4.5-28 V in, 0.8-20 V out, 3 A max, 22 x 17 x 4 mm | ElectroDragon product page, https://electrodragon.com/product/tiny-dc-step-adj-power-module | mp1584en-module-electrodragon.html, f6943b538c01 |
| S19 | 2S 7.4 V 1200 mAh 14500 Li-ion pack, SM-2P plug, 54 x 28 x 14 mm (UpgradeRC); 30 x 54 x 15 mm, 46 g, SM-2P, protection board pictured (KBT) | https://upgraderc.be/en/products/7-4v-1200mah-14500-li-ion-battery ; https://kbtbattery.com/product/7-4v-800mah-1500mah-15c-high-drain-discharge-lithium-ion-battery-packs-for-rc-cars | battery-2s-14500-upgraderc.html, de7c85430c1a ; battery-2s-kbt.html, 2d0e873859b4 |
| S20 | 2S BMS board HX-2S-D01 type: 41 x 16 x 3.5 mm, over-discharge 2.9 V +-0.05 per cell, over-charge 4.25 V +-0.05, 8 A working current, short-circuit protection, pads B+ / B- / BM / P+ / P- (read 2026-12-25) | amazon.com listing JZK B09VGH38Y5 (feature bullets + photos); AliExpress 3256807318485228 (title "HX-2S-D01 8A 2S 7.4V", photo 41 mm x 16 mm) | reports/maker-originals-2026-12-24/o2/fix/amz-dp.json, sheets/amz-B09VGH38Y5.jpg, sheets/ae-3256807318485228.jpg |

Assumed, not from a maker drawing (marked in `cad/params.py` and `docs/risks.md`): wheel hub boss diameter 9 mm
(S12b scaled), ESP32-S3-WROOM-1 antenna overhang 6.3 mm and module 18 x 25.5 x 3.1 mm (secondary pages that quote the
module datasheet), copper ring of a QTR pin hole 0.9 mm radius, TB6612 clone size, battery pack size range, 3/4 in
ball nominal size, bought-part masses in the mass budget.
