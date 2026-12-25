"""Line maze robot: every dimension a builder may change, in mm.

Frame: x right, y forward, z up; origin on the ground under the middle of the wheel axle.
Bought-part dimensions cite docs/sources.md (S-ids). Clearances are named *_CLR.
"""

# ---- envelope we design for (S13 CIRC / S14 Manitoba LMA line-maze rules; docs/sources.md) ----
ENVELOPE_MAX = 150.0      # robot must fit a 15 x 15 cm square (one LMA grid cell, < CIRC 7.5 in grid)
LINE_W = 19.0             # 3/4 in black tape (S13); 18 mm (S14) and 15-20 mm also work with the 9.525 mm sensor pitch

# ---- printing / generic fits (docs/design-rules.md, shared with O1) ----
MIN_WALL = 1.6
SLIDE_CLR = 0.2           # sliding fit per side
LOOSE_CLR = 0.3           # loose locating fit per side
MOVE_CLR = 1.0            # minimum clearance around anything that turns
M2_CLEAR = 2.4            # ISO 273 medium (S10)
M3_CLEAR = 3.4            # ISO 273 medium (S10)
M3_INSERT_HOLE = 4.0      # heat-set insert M3 x 5.7 pilot hole (S11)
M3_INSERT_LEN = 5.7
M3_INSERT_OD = 4.4        # knurl OD of the stand-in; > hole = declared melt-in fit
INSERT_HOLE_DEPTH = 7.0
M3_HEAD_D = 5.5           # ISO 4762 M3 head
M3_HEAD_H = 3.0
M3_CBORE_D = 6.2          # counterbore for an M3 socket head
M2_HEAD_D = 3.8           # ISO 4762 M2 head
M2_HEAD_H = 2.0
M2_CBORE_D = 4.4
M2_NUT_AF = 4.0           # ISO 4032 M2
M2_NUT_T = 1.6

# ---- deck (the one big printed part) ----
DECK_Z0 = 36.0            # underside; wheel tops are at 34.0 -> 2.0 mm moving clearance
DECK_T = 2.4
DECK_TOP = DECK_Z0 + DECK_T
DECK_HALF_W = 50.0
DECK_Y0 = -80.0           # rear edge
DECK_Y1 = 52.0            # front edge (legs of the sensor mount stay inside the corner chamfer)
DECK_CORNER = 4.0         # 45 degree corner chamfer
RIB_T = 2.0               # stiffening skirt under the deck edges
RIB_H = 6.0
RIB_WHEEL_GAP_Y = 19.5    # skirt is cut away for |y| < this above the wheels

# ---- drive: N20-format micro metal gearmotor (S3 Pololu drawing p.7, HPCB, no encoder) ----
MOTOR_W = 12.0            # along y
MOTOR_H = 10.0            # along z (flats)
GEARBOX_L = 9.0
MOTOR_CAN_L = 15.4
MOTOR_OL = 25.6
SHAFT_D = 3.0
SHAFT_L = 10.0
GEARBOX_FACE_X = 38.5
WHEEL_D = 34.0            # 34 x 7 mm N20 wheel (S12b listing drawing: rim 28.6, 2.0 mm hub boss)
WHEEL_W = 7.0
WHEEL_BOSS_D = 9.0        # hub boss diameter, scaled from the S12b drawing (not dimensioned there; risk R3)
WHEEL_BOSS_L = 2.0
BOSS_GAP = 1.5            # gearbox face to hub boss (guide: press the wheel on with a 1.5 mm shim)
WHEEL_X0 = GEARBOX_FACE_X + BOSS_GAP + WHEEL_BOSS_L   # 42.0 inner face of the tyre
WHEEL_X1 = WHEEL_X0 + WHEEL_W                         # 49.0
AXLE_Z = WHEEL_D / 2.0                                # 17.0
MOTOR_Z0 = AXLE_Z - MOTOR_H / 2                       # 12.0
MOTOR_Z1 = AXLE_Z + MOTOR_H / 2                       # 22.0

# pedestal hangs from the deck onto the motor top; lips either side carry the clamp inserts
PED_X0 = 16.0
PED_X1 = 37.5
LIP_W = 7.6               # insert 4.0 + 2 x 1.8 wall
LIP_Y0 = MOTOR_W / 2 + SLIDE_CLR                      # 6.2 lip inner face
LIP_Y1 = LIP_Y0 + LIP_W                               # 13.8
CLAMP_T = 2.2
CLAMP_GAP = 0.4           # lip bottom to clamp top, so the screws pull the clamp onto the motor
LIP_Z0 = MOTOR_Z0 + CLAMP_GAP                         # 12.4
CLAMP_X0 = 17.0
CLAMP_X1 = 37.0
CLAMP_SCREW_X = 27.0      # mid clamp, so one clamp part fits left and right
CLAMP_SCREW_Y = LIP_Y0 + LIP_W / 2                    # 10.0

# ---- line sensor: QTR-8A-format bar (S15 Pololu dimension drawing) ----
QTR_L = 74.9              # along x
QTR_W = 12.7              # along y
QTR_PCB_T = 1.57
QTR_PARTS_H = 1.5         # parts on the sensor side (profile view)
QTR_PITCH = 9.525
QTR_SENSOR_EDGE = 2.8     # sensor centre line from the front long edge
QTR_END_SENSOR = 4.1      # outer sensor centre from the board end
QTR_HOLE_D = 2.18
QTR_HOLE_EDGE = 2.5       # holes 2.5 from the back long edge and 2.5 from the ends (outer pair 69.9 apart)
QTR_PIN_EDGE = 1.27       # header row from the back long edge
QTR_PIN_X = (-30.5, 31.7) # span of the pin holes along x (S15 connector callouts)
SENSOR_GAP = 3.0          # sensor face to ground (S15: optimal 3 mm, max 6 mm)
SENSOR_Y = 45.0           # sensor row ahead of the axle
QTR_Y1 = SENSOR_Y + QTR_SENSOR_EDGE                   # 47.8 front edge
QTR_Y0 = QTR_Y1 - QTR_W                               # 35.1 back edge
QTR_Z0 = SENSOR_GAP + QTR_PARTS_H                     # 4.5 PCB underside
QTR_Z1 = QTR_Z0 + QTR_PCB_T                           # 6.07 PCB top
QTR_HOLE_X = QTR_L / 2 - QTR_HOLE_EDGE                # 34.95
QTR_HOLE_Y = QTR_Y0 + QTR_HOLE_EDGE                   # 37.6

QTR_PIN_PAD_R = 0.9      # copper ring around a 1.02 mm pin hole (assumed; keep-out for the mount)

# sensor mount: two legs under the deck front, a cross beam and two forked arms over the board ends.
# Board clamp per end: M2 x 8 from below (head under the board), M2 nut on the board top as spacer,
# arm, second M2 nut on top of the arm. The arm hole is a U-slot open towards the board centre, because the
# outermost pin hole (x 31.73) is only 3.45 mm from the mounting hole.
LEG_X0 = 38.0
LEG_X1 = 47.0
LEG_Y0 = 31.4
LEG_Y1 = 45.5
LEG_SCREW_X = (LEG_X0 + LEG_X1) / 2
LEG_SCREW_Y = (35.0, 41.5)    # two M3 per leg
ARM_X0 = 32.8             # arm inner face: clear of the outermost pin pad (31.73 + 0.9 = 32.63)
ARM_Y0 = 34.1
ARM_Y1 = 41.1
ARM_Z0 = QTR_Z1 + M2_NUT_T                            # 7.67: arm rests on the spacer nut
ARM_T = 2.4
ARM_Z1 = ARM_Z0 + ARM_T
BEAM_Y0 = 40.6
BEAM_Y1 = 44.6
BEAM_Z0 = ARM_Z0          # beam starts on the bed with the arms and legs (prints without supports)
BEAM_Z1 = 15.0
M2_SCREW_L = 8.0

# ---- caster: 3/4 in chrome steel ball (S16 nominal 19.05 mm) in a printed tower ----
BALL_D = 19.05
CASTER_Y = -62.0
BALL_CLR = 0.3            # ball to cavity wall, per side
CAVITY_D = BALL_D + 2 * BALL_CLR
TOWER_OD = 24.0
LIP_ID = 16.0             # cap lip; ball surface at r = 8 is 4.35 above ground
CAP_PLAY = 0.3            # ball can drop this far before it rests on the lip (robot lifted)
CAP_T = 1.6
CAP_LUG = 10.0            # square lugs either side, x = +-CAP_LUG_X
CAP_LUG_X = 16.5
CAP_LUG_TOP = 10.0        # cap lugs meet the tower lugs here
CAP_CBORE_SEAT = 7.0      # screw head seat height inside the cap lug

# ---- controller: ESP32-S3-DevKitC-1 v1.1 (S17 Espressif drawing) ----
ESP_L = 62.74
ESP_W = 25.4
ESP_PCB_T = 1.6
ESP_PIN_EDGE = 1.27       # header rows 1.27 in from each long edge (22.86 apart)
ESP_PIN_FIRST = 8.00      # first pin from the USB end
ESP_PINS = 22
ESP_ANT = 6.3             # module antenna overhang past the far end (S17a)
ESP_HDR_PLASTIC = 2.5     # header spacer height
ESP_PIN_BELOW = 6.0       # pin length below the spacer
ESP_USB_X1 = 34.57        # USB end of the board (right side); board + antenna centred on x = 0
ESP_Y0 = 17.0             # board back edge (rear)
ESP_SLOT_CLR = 0.3        # slot around the header spacer, per side

# ---- on the deck ----
TB_POCKET = (-47.0, -26.0, -44.0, -23.0)   # x0, x1, y0, y1: 21 x 21 for the 15.2 x 20.3 carrier (S7) or 20 x 20 clones
BUCK_POCKET = (24.0, 47.0, -44.0, -25.0)   # 22 x 17 x 4 module (S18) + 0.5 per side
POCKET_RIM_H = 1.6
POCKET_RIM_W = 1.6

BATTERY = (55.0, 30.0, 15.0)              # 2S 7.4 V 14500 pack, typical listing (S19), long side along y
BATTERY_XY = (0.0, -50.0)
BATTERY_STOP = (-14.0, 14.0, -22.3, -20.3)   # low front stop only (no closed bay: pack sizes vary); x0, x1, y0, y1
BATTERY_STOP_H = 4.0
STRAP_SLOT = (2.5, 13.0)                  # 12-12.5 mm hook-and-loop strap
STRAP_SLOTS = [(18.5, -50.0), (-18.5, -50.0)]
# 2S BMS (battery protection, originals rule 8): HX-2S-D01 type board 41 x 16 x 3.5 mm (S20: JZK B09VGH38Y5 bullets,
# AE 3256807318485228 photo), on 1 mm foam tape between the battery stop (y -20.3) and the ESP32 (y 17); pads up.
BMS = (41.0, 16.0, 3.5)                    # x, y, z (board + parts)
BMS_XY = (0.0, -8.0)
BMS_TAPE = 1.0

SWITCH_CUTOUT = (9.2, 14.0)               # KCD11 mini rocker (S8)
SWITCH_XY = (38.0, -62.0)
BUTTON_HOLE_D = 7.2                       # PBS-110, 7 mm hole (S9)
START_XY = (-36.0, -56.0)
MODE_XY = (-36.0, -70.0)
# wire slots through the deck: (x0, x1), (y0, y1)
WIRE_SLOTS = [((-23.0, -18.0), (-42.0, -26.0)),   # driver: motor leads + logic wires down to the ESP32
              ((18.0, 23.0), (-42.0, -27.0)),     # buck: 5 V lead down to the ESP32 5V pin
              ((24.0, 30.0), (-74.0, -66.0))]     # battery pigtail to the rocker switch

# ---- print settings used for the estimates (docs/design-rules.md) ----
PLA_DENSITY = 1.24
PERIMETER_T = 1.2
INFILL = 0.30
FLOW_MM3_S = 8.0
