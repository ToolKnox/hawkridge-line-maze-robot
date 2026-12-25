"""Sensor mount: two legs screwed under the deck front (2 x M3 x 8 into heat-set inserts per leg), a cross beam,
and two forked arms that clamp the ends of the QTR-8A-format sensor bar.

Per board end: M2 x 8 from below through the board's mounting hole, an M2 nut on the board top (spacer), the arm
(U-slot open towards the board centre), a second M2 nut on top. Modelled in the assembly frame.
Prints as modelled: arms, beam and leg feet share the bottom plane z = ARM_Z0, so everything grows up from the
bed without supports.
"""
from params import *
from geom import box, zcyl


def make():
    m = None
    for s in (1, -1):
        leg = box(s * LEG_X0, s * LEG_X1, LEG_Y0, LEG_Y1, ARM_Z0, DECK_Z0)
        arm = box(s * ARM_X0, s * LEG_X0 + s * 0.01, ARM_Y0, ARM_Y1, ARM_Z0, ARM_Z1)
        part = leg.union(arm)
        m = part if m is None else m.union(part)
    m = m.union(box(-LEG_X1 + 0.5, LEG_X1 - 0.5, BEAM_Y0, BEAM_Y1, BEAM_Z0, BEAM_Z1))
    for s in (1, -1):
        # U-slot for the M2 screw, open towards the board centre
        hx = s * QTR_HOLE_X
        m = m.cut(zcyl(hx, QTR_HOLE_Y, ARM_Z0 - 1, ARM_Z1 + 1, M2_CLEAR))
        m = m.cut(box(hx, s * (ARM_X0 - 1), QTR_HOLE_Y - M2_CLEAR / 2, QTR_HOLE_Y + M2_CLEAR / 2, ARM_Z0 - 1, ARM_Z1 + 1))
        # heat-set inserts in the leg tops
        for y in LEG_SCREW_Y:
            m = m.cut(zcyl(s * LEG_SCREW_X, y, DECK_Z0 - INSERT_HOLE_DEPTH, DECK_Z0 + 1, M3_INSERT_HOLE))
    return m


if __name__ == "__main__":
    v = make().val()
    print("sensor mount valid", v.isValid(), round(v.Volume(), 1), v.BoundingBox().__dict__)
