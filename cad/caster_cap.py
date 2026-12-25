"""Caster cap: lower part of the ball cavity with the retaining lip, plus two lugs with counterbored M3 x 8 holes
that screw up into heat-set inserts in the chassis tower lugs.

Ball resting on the ground touches the tower roof; the lip only catches the ball when the robot is lifted.
Prints lip-down as modelled (the cavity above the lip is wider than the lip: no overhang).
"""
import math
from params import *
from geom import box, zcyl

LIP_CONTACT_Z = BALL_D / 2 - math.sqrt((BALL_D / 2) ** 2 - (LIP_ID / 2) ** 2)   # 4.355
CAP_LIP_TOP = LIP_CONTACT_Z - CAP_PLAY                                           # 4.055
CAP_Z0 = CAP_LIP_TOP - CAP_T                                                      # 2.455


def make():
    c = zcyl(0, CASTER_Y, CAP_Z0, CAP_LUG_TOP, TOWER_OD)
    for s in (1, -1):
        c = c.union(box(s * (CAP_LUG_X - CAP_LUG / 2), s * (CAP_LUG_X + CAP_LUG / 2),
                        CASTER_Y - CAP_LUG / 2, CASTER_Y + CAP_LUG / 2, CAP_Z0, CAP_LUG_TOP))
    c = c.cut(zcyl(0, CASTER_Y, CAP_LIP_TOP, CAP_LUG_TOP + 1, CAVITY_D))
    c = c.cut(zcyl(0, CASTER_Y, CAP_Z0 - 1, CAP_LIP_TOP + 0.01, LIP_ID))
    for s in (1, -1):
        x = s * CAP_LUG_X
        c = c.cut(zcyl(x, CASTER_Y, CAP_Z0 - 1, CAP_CBORE_SEAT, M3_CBORE_D))
        c = c.cut(zcyl(x, CASTER_Y, CAP_Z0 - 1, CAP_LUG_TOP + 1, M3_CLEAR))
    return c


if __name__ == "__main__":
    v = make().val()
    print("caster cap valid", v.isValid(), round(v.Volume(), 1), round(CAP_Z0, 3), round(CAP_LIP_TOP, 3))
