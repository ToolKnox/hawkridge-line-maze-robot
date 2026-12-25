"""Chassis = the deck and everything that hangs under it: motor pedestals with insert lips, caster tower with roof,
skirt ribs, ESP32 header slots, driver/buck locating rims, battery stop, strap/wire slots, switch and button holes.

Modelled in the assembly frame. Prints deck-top-down (rotated 180 deg about x): every feature then grows upwards
from the bed, no supports.
"""
from params import *
from geom import box, zcyl, plate_outline


def esp_slots():
    """Two through-slots for the header spacer strips of an ESP32-S3-DevKitC-1 lying on the deck."""
    x_usb = ESP_USB_X1
    x_first = x_usb - ESP_PIN_FIRST
    x_last = x_first - (ESP_PINS - 1) * 2.54
    sx0, sx1 = x_last - 1.27 - ESP_SLOT_CLR, x_first + 1.27 + ESP_SLOT_CLR
    rows = (ESP_Y0 + ESP_PIN_EDGE, ESP_Y0 + ESP_W - ESP_PIN_EDGE)
    return [(sx0, sx1, r - 1.27 - ESP_SLOT_CLR, r + 1.27 + ESP_SLOT_CLR) for r in rows]


def rim(x0, x1, y0, y1, z0, h, w):
    o = box(x0 - w, x1 + w, y0 - w, y1 + w, z0, z0 + h)
    return o.cut(box(x0, x1, y0, y1, z0 - 1, z0 + h + 1))


def make():
    hw = DECK_HALF_W
    body = plate_outline(-hw, hw, DECK_Y0, DECK_Y1, DECK_CORNER, DECK_Z0, DECK_TOP)

    # skirt ribs under the edges (cut away above the wheels)
    outer = plate_outline(-hw, hw, DECK_Y0, DECK_Y1, DECK_CORNER, DECK_Z0 - RIB_H, DECK_Z0 + 0.01)
    inner = plate_outline(-hw + RIB_T, hw - RIB_T, DECK_Y0 + RIB_T, DECK_Y1 - RIB_T, DECK_CORNER - 0.8,
                          DECK_Z0 - RIB_H - 1, DECK_Z0 + 1)
    skirt = outer.cut(inner)
    for s in (1, -1):
        skirt = skirt.cut(box(s * (hw - RIB_T - 1), s * (hw + 1), -RIB_WHEEL_GAP_Y, RIB_WHEEL_GAP_Y,
                              DECK_Z0 - RIB_H - 1, DECK_Z0 - 0.001))
    body = body.union(skirt)

    # motor pedestals: block on the motor top + two lips either side, down to the clamp
    for s in (1, -1):
        body = body.union(box(s * PED_X0, s * PED_X1, -LIP_Y1, LIP_Y1, MOTOR_Z1, DECK_Z0 + 0.01))
        for dy in (1, -1):
            body = body.union(box(s * PED_X0, s * PED_X1, dy * LIP_Y0, dy * LIP_Y1, LIP_Z0, MOTOR_Z1 + 0.01))

    # caster tower: OD from the cap interface up into the deck, two insert lugs
    body = body.union(zcyl(0, CASTER_Y, CAP_LUG_TOP, DECK_Z0 + 0.01, TOWER_OD))
    for s in (1, -1):
        body = body.union(box(s * (CAP_LUG_X - CAP_LUG / 2), s * (CAP_LUG_X + CAP_LUG / 2),
                              CASTER_Y - CAP_LUG / 2, CASTER_Y + CAP_LUG / 2, CAP_LUG_TOP, DECK_Z0 + 0.01))

    # on top: locating rims for driver and buck, battery front stop
    for (x0, x1, y0, y1) in (TB_POCKET, BUCK_POCKET):
        body = body.union(rim(x0, x1, y0, y1, DECK_TOP - 0.01, POCKET_RIM_H + 0.01, POCKET_RIM_W))
    bx0, bx1, by0, by1 = BATTERY_STOP
    body = body.union(box(bx0, bx1, by0, by1, DECK_TOP - 0.01, DECK_TOP + BATTERY_STOP_H))

    # ---- cuts ----
    # caster cavity (ball sits against the roof at z = BALL_D)
    body = body.cut(zcyl(0, CASTER_Y, CAP_LUG_TOP - 1, BALL_D, CAVITY_D))
    for s in (1, -1):
        body = body.cut(zcyl(s * CAP_LUG_X, CASTER_Y, CAP_LUG_TOP - 1, CAP_LUG_TOP + INSERT_HOLE_DEPTH, M3_INSERT_HOLE))
    # clamp inserts in the lips
    for s in (1, -1):
        for dy in (1, -1):
            body = body.cut(zcyl(s * CLAMP_SCREW_X, dy * CLAMP_SCREW_Y, LIP_Z0 - 1, LIP_Z0 + INSERT_HOLE_DEPTH,
                                 M3_INSERT_HOLE))
    # sensor-mount screws (clearance through the deck)
    for s in (1, -1):
        for y in LEG_SCREW_Y:
            body = body.cut(zcyl(s * LEG_SCREW_X, y, DECK_Z0 - 1, DECK_TOP + 1, M3_CLEAR))
    # ESP32 header slots, wire slots, strap slots, switch, buttons
    for (x0, x1, y0, y1) in esp_slots():
        body = body.cut(box(x0, x1, y0, y1, DECK_Z0 - 1, DECK_TOP + 1))
    for (xs, ys) in WIRE_SLOTS:
        body = body.cut(box(xs[0], xs[1], ys[0], ys[1], DECK_Z0 - 1, DECK_TOP + 1))
    for (x, y) in STRAP_SLOTS:
        w, l = STRAP_SLOT
        body = body.cut(box(x - w / 2, x + w / 2, y - l / 2, y + l / 2, DECK_Z0 - 1, DECK_TOP + 1))
    sw, sl = SWITCH_CUTOUT
    body = body.cut(box(SWITCH_XY[0] - sw / 2, SWITCH_XY[0] + sw / 2, SWITCH_XY[1] - sl / 2, SWITCH_XY[1] + sl / 2,
                        DECK_Z0 - 1, DECK_TOP + 1))
    for (x, y) in (START_XY, MODE_XY):
        body = body.cut(zcyl(x, y, DECK_Z0 - 1, DECK_TOP + 1, BUTTON_HOLE_D))
    return body


if __name__ == "__main__":
    s = make().val()
    print("chassis valid", s.isValid(), "volume", round(s.Volume(), 1), "bbox", s.BoundingBox().__dict__)
