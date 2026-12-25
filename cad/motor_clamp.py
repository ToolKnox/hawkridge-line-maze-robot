"""Motor clamp: flat strap under one N20 motor, two M3 x 8 up into the heat-set inserts in the pedestal lips.

Modelled under the right motor (side=+1) in the assembly frame; the same part fits the left motor.
Prints flat (top face down; it is a plain plate).
"""
from params import *
from geom import box, zcyl


def make(side=1):
    s = side
    c = box(s * CLAMP_X0, s * CLAMP_X1, -LIP_Y1, LIP_Y1, MOTOR_Z0 - CLAMP_T, MOTOR_Z0)
    for dy in (1, -1):
        c = c.cut(zcyl(s * CLAMP_SCREW_X, dy * CLAMP_SCREW_Y, MOTOR_Z0 - CLAMP_T - 1, MOTOR_Z0 + 1, M3_CLEAR))
    return c


if __name__ == "__main__":
    v = make().val()
    print("clamp valid", v.isValid(), round(v.Volume(), 1))
