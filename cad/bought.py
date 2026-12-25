"""Stand-ins for bought parts, built from datasheet dimensions (docs/sources.md S-ids).

Each returns a cadquery Workplane in the assembly frame. Masses (MASS_G) are typical values for the mass budget and
the centre-of-mass check only.
"""
import math
import cadquery as cq
from params import *
from geom import box, zcyl, xcyl, hex_prism, sphere

MASS_G = dict(motor=10.0, wheel=4.0, ball=28.2, qtr=3.1, esp32=9.0, driver=2.0, buck=3.0, battery=46.0,
              rocker=2.0, button=2.0, fasteners=8.0, wires=12.0, strap=3.0, bms=3.0)


def motor(side=1):
    """N20-format gearmotor, S3 p.7: 12 x 10 section, gearbox 9, can 15.4, shaft 3 x 10, rear boss 5."""
    s = side
    fx = s * GEARBOX_FACE_X
    y0, y1 = -MOTOR_W / 2, MOTOR_W / 2
    m = box(fx, fx - s * GEARBOX_L, y0, y1, MOTOR_Z0, MOTOR_Z1)
    cx0, cx1 = fx - s * GEARBOX_L, fx - s * (GEARBOX_L + MOTOR_CAN_L)
    can = xcyl(0, AXLE_Z, cx0, cx1, MOTOR_W).intersect(box(cx0, cx1, y0, y1, MOTOR_Z0, MOTOR_Z1))
    m = m.union(can)
    m = m.union(xcyl(0, AXLE_Z, cx1, fx - s * (MOTOR_OL - 0.01), 5.0))
    shaft = xcyl(0, AXLE_Z, fx, fx + s * SHAFT_L, SHAFT_D)
    return m, shaft


def wheel(side=1, angle=0.0):
    """34 x 7 mm wheel (S12b) with a 2 mm hub boss towards the motor; three spoke windows make rotation visible."""
    s = side
    w = xcyl(0, AXLE_Z, s * WHEEL_X0, s * WHEEL_X1, WHEEL_D)
    w = w.union(xcyl(0, AXLE_Z, s * (WHEEL_X0 - WHEEL_BOSS_L), s * WHEEL_X0 + s * 0.01, WHEEL_BOSS_D))
    w = w.cut(xcyl(0, AXLE_Z, s * (WHEEL_X0 - WHEEL_BOSS_L - 1), s * (WHEEL_X1 + 1), SHAFT_D))
    for k in range(3):
        a = math.radians(angle + 120 * k)
        w = w.cut(xcyl(8.0 * math.cos(a), AXLE_Z + 8.0 * math.sin(a), s * (WHEEL_X0 - 0.5), s * (WHEEL_X1 + 1), 6.0))
    return w


def ball():
    return sphere(0, CASTER_Y, BALL_D / 2, BALL_D)


def qtr_sensor_x():
    x0 = -QTR_L / 2 + QTR_END_SENSOR
    return [x0 + i * QTR_PITCH for i in range(8)]


def qtr_hole_xy():
    """Four 2.18 mm holes (S15): outer pair 2.5 from the ends, inner pair 16.5 / 21.6 from the -x end."""
    y = QTR_HOLE_Y
    return [(QTR_HOLE_X, y), (-QTR_HOLE_X, y), (-QTR_L / 2 + 16.5, y), (-QTR_L / 2 + 21.6, y)]


def qtr():
    b = box(-QTR_L / 2, QTR_L / 2, QTR_Y0, QTR_Y1, QTR_Z0, QTR_Z1)
    for (x, y) in qtr_hole_xy():
        b = b.cut(zcyl(x, y, QTR_Z0 - 1, QTR_Z1 + 1, QTR_HOLE_D))
    for x in qtr_sensor_x():
        b = b.union(box(x - 1.5, x + 1.5, SENSOR_Y - 1.8, SENSOR_Y + 1.8, QTR_Z0 - QTR_PARTS_H, QTR_Z0 + 0.01))
    return b


def esp32():
    """ESP32-S3-DevKitC-1 v1.1 (S17): PCB 62.74 x 25.4, module with 6.3 mm antenna overhang, two 22-pin header
    strips (spacer 2.5 mm, pins down) at 1.27 mm from the long edges, first pin 8.00 mm from the USB end."""
    x1 = ESP_USB_X1
    x0 = x1 - ESP_L
    y0, y1 = ESP_Y0, ESP_Y0 + ESP_W
    z0 = DECK_TOP
    b = box(x0, x1, y0, y1, z0, z0 + ESP_PCB_T)
    b = b.union(box(x0 - ESP_ANT, x0 - ESP_ANT + 25.5, (y0 + y1) / 2 - 9, (y0 + y1) / 2 + 9, z0 + ESP_PCB_T,
                    z0 + ESP_PCB_T + 3.1))
    for (ux0, ux1) in ((1.9, 10.1), (15.3, 23.5)):   # two USB-C sockets at the USB end
        b = b.union(box(x1 - 6.3, x1 - 1.03, y0 + ux0, y0 + ux1, z0 + ESP_PCB_T, z0 + ESP_PCB_T + 3.2))
    xf = x1 - ESP_PIN_FIRST
    xl = xf - (ESP_PINS - 1) * 2.54
    for r in (y0 + ESP_PIN_EDGE, y1 - ESP_PIN_EDGE):
        b = b.union(box(xl - 1.27, xf + 1.27, r - 1.27, r + 1.27, z0 - ESP_HDR_PLASTIC, z0 + 0.01))
        b = b.union(box(xl - 0.32, xf + 0.32, r - 0.32, r + 0.32, z0 - ESP_HDR_PLASTIC - ESP_PIN_BELOW,
                        z0 - ESP_HDR_PLASTIC + 0.01))
    return b


def esp_pin_xy():
    xf = ESP_USB_X1 - ESP_PIN_FIRST
    rows = (ESP_Y0 + ESP_PIN_EDGE, ESP_Y0 + ESP_W - ESP_PIN_EDGE)
    return [(xf - i * 2.54, r) for r in rows for i in range(ESP_PINS)]


def driver():
    """TB6612FNG carrier 0.60 x 0.80 in (S7), headers soldered pins up."""
    x0, x1, y0, y1 = TB_POCKET
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    w, l = 15.24, 20.32
    b = box(cx - w / 2, cx + w / 2, cy - l / 2, cy + l / 2, DECK_TOP, DECK_TOP + 1.6)
    for xx in (cx - w / 2 + 1.27, cx + w / 2 - 1.27):
        b = b.union(box(xx - 1.27, xx + 1.27, cy - l / 2 + 0.3, cy + l / 2 - 0.3, DECK_TOP + 1.6, DECK_TOP + 10.1))
    return b


def buck():
    """MP1584EN module 22 x 17 x 4 mm (S18): PCB + inductor + trimmer."""
    x0, x1, y0, y1 = BUCK_POCKET
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    b = box(cx - 11, cx + 11, cy - 8.5, cy + 8.5, DECK_TOP, DECK_TOP + 1.2)
    b = b.union(box(cx - 3.5, cx + 3.5, cy - 3.5, cy + 3.5, DECK_TOP + 1.2, DECK_TOP + 4.0))
    b = b.union(box(cx + 5, cx + 9.5, cy - 7.5, cy - 3.0, DECK_TOP + 1.2, DECK_TOP + 4.0))
    return b


def battery():
    L, W, H = BATTERY          # 55 along y, 30 along x
    x, y = BATTERY_XY
    return box(x - W / 2, x + W / 2, y - L / 2, y + L / 2, DECK_TOP, DECK_TOP + H)


def bms():
    """2S BMS board 41 x 16 x 3.5 mm (S20) on foam tape (BMS_TAPE) on the deck top; tape included in the stand-in."""
    L, W, H = BMS
    x, y = BMS_XY
    return box(x - L / 2, x + L / 2, y - W / 2, y + W / 2, DECK_TOP, DECK_TOP + BMS_TAPE + H)


def rocker():
    x, y = SWITCH_XY
    cw, cl = SWITCH_CUTOUT
    body = box(x - cw / 2 + 0.1, x + cw / 2 - 0.1, y - cl / 2 + 0.1, y + cl / 2 - 0.1, DECK_Z0 - 12, DECK_TOP)
    bezel = box(x - 5.25, x + 5.25, y - 7.5, y + 7.5, DECK_TOP, DECK_TOP + 2)
    return body.union(bezel).union(box(x - 3.5, x + 3.5, y - 5.5, y + 5.5, DECK_TOP + 2, DECK_TOP + 5))


def button(xy):
    x, y = xy
    b = zcyl(x, y, DECK_Z0 - 14, DECK_TOP + 2, 7.0)
    b = b.union(cq.Workplane("XY").polygon(6, 10.0).extrude(2.0).translate((x, y, DECK_Z0 - 2.0)))  # nut under the deck
    b = b.union(zcyl(x, y, DECK_TOP + 2, DECK_TOP + 6, 5.0))
    return b


def m3_insert(x, y, z_entry, into=-1):
    """Insert flush with the face at z_entry, going into the part in direction `into` (-1 = down, +1 = up)."""
    z_end = z_entry + into * M3_INSERT_LEN
    t = zcyl(x, y, z_entry, z_end, M3_INSERT_OD)
    return t.cut(zcyl(x, y, min(z_entry, z_end) - 1, max(z_entry, z_end) + 1, 3.0))


def screw(x, y, z_seat, length, d, head_d, head_h, up=True):
    """Socket head screw: head on the seat face, shank going up (up=True) or down from it."""
    if up:
        return zcyl(x, y, z_seat, z_seat + length, d).union(zcyl(x, y, z_seat - head_h, z_seat, head_d))
    return zcyl(x, y, z_seat - length, z_seat, d).union(zcyl(x, y, z_seat, z_seat + head_h, head_d))


def m2_nut(x, y, z0):
    n = hex_prism(x, y, z0, z0 + M2_NUT_T, M2_NUT_AF)
    return n.cut(zcyl(x, y, z0 - 1, z0 + M2_NUT_T + 1, 2.0))
