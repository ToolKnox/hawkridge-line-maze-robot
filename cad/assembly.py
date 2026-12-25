"""Assembly: printed parts + bought stand-ins + fasteners, in the assembly frame.

parts()       -> list of dicts: name, kind (printed|bought|fastener), shape (cq.Workplane), colour (r,g,b)
SCREWS        -> every screw with its axis and the two parts that must both carry a hole on that axis
declared(a,b) -> reason when an overlap between parts a and b is intended (melt-in inserts, threads, press fits)
"""
from params import *
import chassis, motor_clamp, sensor_mount, caster_cap, bought as B

PLA_ORANGE = (0.93, 0.45, 0.12)
PLA_GREY = (0.30, 0.31, 0.34)
GOLD = (0.80, 0.65, 0.25)
STEEL = (0.55, 0.55, 0.58)

# --- every screw: p = point on the axis, d = axis direction, holes = part -> expected hole diameter ---
SCREWS = []
for s, tag in ((1, "R"), (-1, "L")):
    for dy, k in ((1, "a"), (-1, "b")):
        SCREWS.append(dict(name=f"clamp {tag}{k} M3x8", p=(s * CLAMP_SCREW_X, dy * CLAMP_SCREW_Y, MOTOR_Z0),
                           d=(0, 0, 1), size="M3x8", length=8.0,
                           holes={f"motor_clamp_{tag}": M3_CLEAR, "chassis": M3_INSERT_HOLE}))
    for i, y in enumerate(LEG_SCREW_Y):
        SCREWS.append(dict(name=f"sensor leg {tag}{i} M3x8", p=(s * LEG_SCREW_X, y, DECK_Z0), d=(0, 0, 1),
                           size="M3x8", length=8.0, holes={"chassis": M3_CLEAR, "sensor_mount": M3_INSERT_HOLE}))
    SCREWS.append(dict(name=f"caster cap {tag} M3x8", p=(s * CAP_LUG_X, CASTER_Y, CAP_LUG_TOP), d=(0, 0, 1),
                       size="M3x8", length=8.0, holes={"caster_cap": M3_CLEAR, "chassis": M3_INSERT_HOLE}))
    SCREWS.append(dict(name=f"sensor bar {tag} M2x8", p=(s * QTR_HOLE_X, QTR_HOLE_Y, QTR_Z1), d=(0, 0, 1),
                       size="M2x8", length=8.0, holes={"sensor_bar": QTR_HOLE_D, "sensor_mount": M2_CLEAR}))


def parts(wheel_angle=0.0):
    P = []
    add = lambda n, k, s, c: P.append(dict(name=n, kind=k, shape=s, colour=c))
    add("chassis", "printed", chassis.make(), PLA_GREY)
    add("sensor_mount", "printed", sensor_mount.make(), PLA_ORANGE)
    add("caster_cap", "printed", caster_cap.make(), PLA_ORANGE)
    add("motor_clamp_R", "printed", motor_clamp.make(1), PLA_ORANGE)
    add("motor_clamp_L", "printed", motor_clamp.make(-1), PLA_ORANGE)
    for s, tag in ((1, "R"), (-1, "L")):
        m, sh = B.motor(s)
        add(f"motor_{tag}", "bought", m, (0.75, 0.75, 0.78))
        add(f"shaft_{tag}", "bought", sh, (0.85, 0.85, 0.85))
        add(f"wheel_{tag}", "bought", B.wheel(s, wheel_angle), (0.10, 0.10, 0.11))
    add("ball", "bought", B.ball(), (0.80, 0.82, 0.86))
    add("sensor_bar", "bought", B.qtr(), (0.55, 0.08, 0.10))
    add("esp32", "bought", B.esp32(), (0.10, 0.20, 0.45))
    add("driver", "bought", B.driver(), (0.55, 0.10, 0.45))
    add("buck", "bought", B.buck(), (0.10, 0.40, 0.25))
    add("battery", "bought", B.battery(), (0.15, 0.35, 0.80))
    add("bms", "bought", B.bms(), (0.12, 0.30, 0.60))
    add("rocker", "bought", B.rocker(), (0.85, 0.10, 0.10))
    add("button_start", "bought", B.button(START_XY), (0.20, 0.70, 0.25))
    add("button_mode", "bought", B.button(MODE_XY), (0.95, 0.80, 0.10))
    # fasteners
    for s, tag in ((1, "R"), (-1, "L")):
        for dy, k in ((1, "a"), (-1, "b")):
            x, y = s * CLAMP_SCREW_X, dy * CLAMP_SCREW_Y
            add(f"insert_clamp_{tag}{k}", "fastener", B.m3_insert(x, y, LIP_Z0, +1), GOLD)
            add(f"screw_clamp_{tag}{k}", "fastener",
                B.screw(x, y, MOTOR_Z0 - CLAMP_T, 8.0, 3.0, M3_HEAD_D, M3_HEAD_H, up=True), STEEL)
        for i, y in enumerate(LEG_SCREW_Y):
            x = s * LEG_SCREW_X
            add(f"insert_leg_{tag}{i}", "fastener", B.m3_insert(x, y, DECK_Z0, -1), GOLD)
            add(f"screw_leg_{tag}{i}", "fastener", B.screw(x, y, DECK_TOP, 8.0, 3.0, M3_HEAD_D, M3_HEAD_H, up=False),
                STEEL)
        x = s * CAP_LUG_X
        add(f"insert_tower_{tag}", "fastener", B.m3_insert(x, CASTER_Y, CAP_LUG_TOP, +1), GOLD)
        add(f"screw_cap_{tag}", "fastener", B.screw(x, CASTER_Y, CAP_CBORE_SEAT, 8.0, 3.0, M3_HEAD_D, M3_HEAD_H, up=True),
            STEEL)
        x = s * QTR_HOLE_X
        add(f"screw_bar_{tag}", "fastener", B.screw(x, QTR_HOLE_Y, QTR_Z0, M2_SCREW_L, 2.0, M2_HEAD_D, M2_HEAD_H, up=True),
            STEEL)
        add(f"nut_bar_spacer_{tag}", "fastener", B.m2_nut(x, QTR_HOLE_Y, QTR_Z1), STEEL)
        add(f"nut_bar_top_{tag}", "fastener", B.m2_nut(x, QTR_HOLE_Y, ARM_Z1), STEEL)
    return P


def declared(a, b):
    """Reason when an overlap between a and b is intended, else None."""
    pair = {a, b}
    if any(n.startswith("insert_") for n in pair) and pair & {"chassis", "sensor_mount"}:
        return "heat-set insert melted into its pilot hole"
    if any(n.startswith("screw_") for n in pair) and any(n.startswith(("insert_", "nut_")) for n in pair):
        return "screw thread in insert/nut"
    if pair in ({"shaft_R", "wheel_R"}, {"shaft_L", "wheel_L"}):
        return "wheel press-fit on D shaft"
    if pair in ({"shaft_R", "motor_R"}, {"shaft_L", "motor_L"}):
        return "shaft leaves gearbox"
    return None


if __name__ == "__main__":
    for p in parts():
        v = p["shape"].val()
        print(p["name"], p["kind"], v.isValid(), round(v.Volume(), 1))
