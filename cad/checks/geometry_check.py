"""Geometry acceptance for line-maze-robot (originals rule 4). Re-runnable by the reviewer:

    cd cad && ../../../.tools/cq-venv/bin/python export.py && ../../../.tools/cq-venv/bin/python checks/geometry_check.py

Checks
 1. every STL in out/stl is manifold (vertices welded by exact position, every edge shared by exactly two
    triangles, consistent orientation, no degenerate triangles) and its bbox equals the CAD part's (tol 0.01 mm)
 2. assembly interference: pairwise intersection volume of every part; overlaps only where declared
 3. every screw has a hole on both parts whose axis lies <= 0.05 mm from the screw axis, with the expected diameter
 4. moving parts: both wheels sampled every 15 deg over 360 deg (no contact except their own shaft); minimum
    distance wheel -> everything else >= MOVE_CLR; ball clearance to the cavity wall and to the cap lip
 5. keep-outs: Dupont plugs under the ESP32 header slots, solder pads of the outermost sensor-bar pins
 6. envelope: 150 x 150 mm footprint, sensor face height, ground contacts = wheels + ball only, ground clearance,
    print-bed fit, centre of mass inside the wheel/ball support triangle, mass and print estimates
Writes checks/results.json (or results-mutation-<m>.json) and prints a summary. Exit code 1 on any failure.
MUTATE=hole|overlap|wheel|slot|gap breaks the design on purpose; the check must then FAIL (self-test).
"""
import itertools
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
sys.path.insert(0, CAD)
os.chdir(CAD)

import cadquery as cq  # noqa: E402
from OCP.BRepAdaptor import BRepAdaptor_Surface  # noqa: E402
from OCP.BRepExtrema import BRepExtrema_DistShapeShape  # noqa: E402
from params import *  # noqa: E402,F401
import assembly  # noqa: E402
import bought  # noqa: E402
import export  # noqa: E402
from geom import box, zcyl  # noqa: E402

TOL_BBOX = 0.01
TOL_AXIS = 0.05
VOL_EPS = 1e-3       # mm^3: below this an intersection is numerical contact
GROUND_MIN = 2.0     # every non-contact part at least this far above the floor
COM_MARGIN = 10.0    # centre of mass at least this far inside the support triangle
STEEL = 7.9e-3       # g/mm^3, fasteners
CHECK_PARTS = ("chassis", "sensor_mount", "caster_cap", "motor_clamp_R", "motor_clamp_L", "sensor_bar")


def read_stl(path):
    data = open(path, "rb").read()
    tris = []
    if data[:5] == b"solid" and b"facet" in data[:400]:
        verts = [tuple(float(v) for v in line.split()[1:4]) for line in data.decode().splitlines()
                 if line.split()[:1] == ["vertex"]]
        tris = [verts[i:i + 3] for i in range(0, len(verts), 3)]
    else:
        n = struct.unpack("<I", data[80:84])[0]
        for i in range(n):
            v = struct.unpack("<12f", data[84 + 50 * i:84 + 50 * i + 48])
            tris.append([v[3:6], v[6:9], v[9:12]])
    return tris


def stl_check(path):
    tris = read_stl(path)
    idx, faces = {}, []
    for t in tris:
        faces.append([idx.setdefault(v, len(idx)) for v in t])
    degenerate = sum(1 for f in faces if len(set(f)) < 3)
    edges = {}
    for f in faces:
        for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])):
            edges.setdefault((min(a, b), max(a, b)), []).append((a, b))
    bad = sum(1 for e in edges.values() if len(e) != 2)
    misoriented = sum(1 for e in edges.values() if len(e) == 2 and e[0] == e[1])
    xs, ys, zs = zip(*idx.keys())
    bb = [min(xs), min(ys), min(zs), max(xs), max(ys), max(zs)]
    return dict(triangles=len(faces), vertices=len(idx), non_manifold_edges=bad, misoriented_edges=misoriented,
                degenerate=degenerate, bbox=[round(v, 4) for v in bb])


def cyl_axes(shape):
    out = []
    for f in shape.Faces():
        if f.geomType() != "CYLINDER":
            continue
        c = BRepAdaptor_Surface(f.wrapped).Cylinder()
        loc, d = c.Location(), c.Axis().Direction()
        out.append(dict(p=(loc.X(), loc.Y(), loc.Z()), d=(d.X(), d.Y(), d.Z()), r=c.Radius()))
    return out


def axis_distance(p0, d0, p1):
    v = [p1[i] - p0[i] for i in range(3)]
    t = sum(v[i] * d0[i] for i in range(3))
    return math.sqrt(sum((v[i] - t * d0[i]) ** 2 for i in range(3)))


def bb_overlap(a, b, m=0.0):
    return not (a.xmax < b.xmin - m or b.xmax < a.xmin - m or a.ymax < b.ymin - m or b.ymax < a.ymin - m or
                a.zmax < b.zmin - m or b.zmax < a.zmin - m)


def inter_vol(a, b):
    try:
        return a.intersect(b).Volume()
    except Exception:  # pragma: no cover
        return float("nan")


def dist(a, b):
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    d.Perform()
    return d.Value()


def apply_mutation():
    m = os.environ.get("MUTATE", "")
    orig = assembly.parts
    if m == "hole":       # one clamp screw 0.1 mm off its holes
        s = assembly.SCREWS[0]
        s["p"] = (s["p"][0] + 0.1, s["p"][1], s["p"][2])
    elif m == "overlap":  # battery sunk 0.5 mm into the deck
        def parts(wheel_angle=0.0):
            P = orig(wheel_angle)
            for p in P:
                if p["name"] == "battery":
                    p["shape"] = p["shape"].translate((0, 0, -0.5))
            return P
        assembly.parts = parts
    elif m == "wheel":    # 3 mm larger tyre: must hit the deck / fail the moving clearance
        orig_w = bought.wheel

        def wheel(side=1, angle=0.0):
            s = side
            return orig_w(side, angle).union(bought.xcyl(0, AXLE_Z, s * WHEEL_X0, s * WHEEL_X1, WHEEL_D + 3.0))
        bought.wheel = wheel

        def parts(wheel_angle=0.0):
            P = orig(wheel_angle)
            for p in P:
                if p["name"].startswith("wheel_"):
                    p["shape"] = wheel(1 if p["name"].endswith("R") else -1, wheel_angle)
            return P
        assembly.parts = parts
    elif m == "slot":     # ESP32 header slots 0.8 mm narrower (clearance is 0.3 per side): spacer must hit the deck
        import chassis
        orig_slots = chassis.esp_slots
        chassis.esp_slots = lambda: [(a + 0.4, b - 0.4, c + 0.4, d - 0.4) for (a, b, c, d) in orig_slots()]
    elif m == "gap":      # sensor bar 1 mm higher than the datasheet's optimum
        def parts(wheel_angle=0.0):
            P = orig(wheel_angle)
            for p in P:
                if p["name"] == "sensor_bar":
                    p["shape"] = p["shape"].translate((0, 0, 1.0))
            return P
        assembly.parts = parts
    return m


def main():
    res, fail = dict(ok=True), []
    res["mutation"] = apply_mutation()

    # 1. STL manifold + bbox (the STL files on disk vs the CAD built now)
    shapes, _ = export.printed_shapes()
    st = {}
    for fname, r in shapes.items():
        cad_bb = [round(v, 4) for v in export.tight_bbox(r["shape"])]
        s = stl_check(os.path.join(CAD, "out", "stl", f"{fname}.stl"))
        s["cad_bbox"] = cad_bb
        s["bbox_max_dev"] = round(max(abs(a - b) for a, b in zip(s["bbox"], cad_bb)), 5)
        s["ok"] = (s["non_manifold_edges"] == 0 and s["misoriented_edges"] == 0 and s["degenerate"] == 0
                   and s["bbox_max_dev"] <= TOL_BBOX)
        if not s["ok"]:
            fail.append(f"stl {fname}")
        st[fname] = s
    res["stl"] = st

    # 2. interference
    P = assembly.parts()
    solids = {p["name"]: p["shape"].val() for p in P}
    kinds = {p["name"]: p["kind"] for p in P}
    boxes = {n: s.BoundingBox() for n, s in solids.items()}
    inter = []
    for a, b in itertools.combinations(sorted(solids), 2):
        if not bb_overlap(boxes[a], boxes[b]):
            continue
        v = inter_vol(solids[a], solids[b])
        if v > VOL_EPS or v != v:
            why = assembly.declared(a, b)
            inter.append(dict(a=a, b=b, volume_mm3=round(v, 4), declared=why))
            if not why:
                fail.append(f"interference {a}/{b} {v:.4f}")
    res["interference"] = inter

    # 3. screw holes
    axes = {n: cyl_axes(solids[n]) for n in CHECK_PARTS}
    sc = []
    for s in assembly.SCREWS:
        row = dict(screw=s["name"], size=s["size"], parts={})
        for part, dia in s["holes"].items():
            cands = [c for c in axes[part] if abs(abs(sum(c["d"][i] * s["d"][i] for i in range(3))) - 1) < 1e-6
                     and abs(2 * c["r"] - dia) < 1e-3]
            best = min((axis_distance(s["p"], s["d"], c["p"]) for c in cands), default=None)
            ok = best is not None and best <= TOL_AXIS
            row["parts"][part] = dict(hole_d=dia, axis_offset=None if best is None else round(best, 5), ok=ok)
            if not ok:
                fail.append(f"hole {s['name']} on {part}")
        sc.append(row)
    res["screws"] = sc

    # 4. moving parts
    others = {n: solids[n] for n in solids if not n.startswith(("wheel_", "shaft_"))}
    travel = []
    for ang in range(0, 360, 15):
        for s, tag in ((1, "R"), (-1, "L")):
            w = bought.wheel(s, ang).val()
            wb = w.BoundingBox()
            hits = [(n, round(inter_vol(w, o), 4)) for n, o in others.items()
                    if bb_overlap(wb, boxes[n]) and inter_vol(w, o) > VOL_EPS]
            travel.append(dict(angle=ang, wheel=tag, hits=hits))
            if hits:
                fail.append(f"wheel {tag} at {ang} hits {hits}")
    wclear = {}
    for tag in "RL":
        w = solids[f"wheel_{tag}"]
        near = {n: o for n, o in others.items() if bb_overlap(w.BoundingBox(), boxes[n], 6.0) and n != f"motor_{tag}"}
        dmin = {n: round(dist(w, o), 3) for n, o in near.items()}
        wclear[tag] = dmin
        for n, d in dmin.items():
            if d < MOVE_CLR - 1e-6:
                fail.append(f"wheel {tag} clearance to {n} {d} < {MOVE_CLR}")
    ball = solids["ball"]
    dropped = ball.translate(cq.Vector(0, 0, -CAP_PLAY))
    ball_clear = dict(to_cap=round(dist(ball, solids["caster_cap"]), 4),
                      to_tower_roof=round(dist(ball, solids["chassis"]), 4),
                      cavity_wall=round(CAVITY_D / 2 - BALL_D / 2, 4),
                      dropped_by_play_to_cap=round(dist(dropped, solids["caster_cap"]), 4),
                      dropped_by_play_overlap_mm3=round(inter_vol(dropped, solids["caster_cap"]), 4))
    # running: ball touches the roof (robot height defined) and is free of the cap; lifted: after dropping
    # CAP_PLAY it rests on the lip (touch, no overlap) so the lip holds it
    if not (ball_clear["to_tower_roof"] < 1e-3 and ball_clear["to_cap"] > 0.05
            and ball_clear["dropped_by_play_to_cap"] < 0.01 and ball_clear["dropped_by_play_overlap_mm3"] < VOL_EPS):
        fail.append(f"ball {ball_clear}")
    res["moving"] = dict(wheel_samples=len(travel), wheel_collisions=[t for t in travel if t["hits"]],
                         wheel_min_distance=wclear, ball=ball_clear)

    # 5. keep-outs
    import chassis
    keep = {}
    for i, (x0, x1, y0, y1) in enumerate(chassis.esp_slots()):
        zone = box(x0, x1, y0 - 1.5, y1 + 1.5, 20.0, DECK_Z0 - ESP_HDR_PLASTIC + 2.4).val()  # Dupont plugs + bend
        hits = [n for n, o in solids.items() if n != "esp32" and bb_overlap(zone.BoundingBox(), boxes[n])
                and inter_vol(zone, o) > VOL_EPS]
        keep[f"dupont_row_{i}"] = hits
        if hits:
            fail.append(f"dupont keep-out {i} hit by {hits}")
    for s in (1, -1):
        px = s * (31.73 if s > 0 else 30.46)
        pad = zcyl(px, QTR_Y0 + QTR_PIN_EDGE, QTR_Z1, QTR_Z1 + 3.0, 2 * QTR_PIN_PAD_R).val()
        hits = [n for n, o in solids.items() if n not in ("sensor_bar",) and bb_overlap(pad.BoundingBox(), boxes[n])
                and inter_vol(pad, o) > VOL_EPS]
        keep[f"end_pin_pad_{'R' if s > 0 else 'L'}"] = hits
        if hits:
            fail.append(f"pin pad keep-out hit by {hits}")
    res["keep_outs"] = keep

    # 6. envelope, ground, bed, mass, centre of mass
    allbb = cq.Compound.makeCompound(list(solids.values())).BoundingBox()
    foot_x, foot_y = allbb.xmax - allbb.xmin, allbb.ymax - allbb.ymin
    sensor_face = boxes["sensor_bar"].zmin
    lows = {n: round(boxes[n].zmin, 3) for n in solids}
    contacts = sorted(n for n, z in lows.items() if z < 1e-3)
    lowest_other = min((z, n) for n, z in lows.items() if n not in contacts)
    env = dict(footprint_x=round(foot_x, 3), footprint_y=round(foot_y, 3), height=round(allbb.zmax - allbb.zmin, 3),
               limit=ENVELOPE_MAX, sensor_face_z=round(sensor_face, 3), ground_contacts=contacts,
               lowest_non_contact=dict(part=lowest_other[1], z=lowest_other[0]))
    env["ok"] = (foot_x <= ENVELOPE_MAX and foot_y <= ENVELOPE_MAX and abs(sensor_face - SENSOR_GAP) < 0.01
                 and contacts == ["ball", "wheel_L", "wheel_R"] and lowest_other[0] >= GROUND_MIN
                 and abs(allbb.zmin) < 1e-6)
    if not env["ok"]:
        fail.append("envelope")
    bed = {}
    for fname, r in shapes.items():
        bb = export.tight_bbox(r["shape"])
        bed[fname] = bb[3] - bb[0] <= 220 and bb[4] - bb[1] <= 220
        if not bed[fname]:
            fail.append(f"bed {fname}")
    env["bed_fit_220"] = bed
    res["envelope"] = env

    est, total_g = {}, 0.0
    for fname, r in shapes.items():
        V = r["shape"].Volume() / 1000.0
        A = r["shape"].Area() / 100.0
        shell = min(V, A * PERIMETER_T / 10.0)
        used = shell + (V - shell) * INFILL
        g = used * PLA_DENSITY
        est[fname] = dict(qty=r["qty"], solid_cm3=round(V, 2), est_filament_g_each=round(g, 1),
                          est_print_min_each=round(used * 1000.0 / FLOW_MM3_S / 60.0))
        total_g += g * r["qty"]
    # masses at their centres for the centre of mass
    src = {v[0]: k for k, v in export.PRINTED.items()}
    pts = []
    for n, s in solids.items():
        k = kinds[n]
        if k == "printed":
            fname = src.get(n, "motor-clamp")
            m = est[fname]["est_filament_g_each"]
        elif k == "fastener":
            m = s.Volume() * STEEL
        else:
            key = n.split("_")[0]
            key = {"sensor": "qtr", "button": "button"}.get(key, key)
            if key == "shaft":
                continue
            m = bought.MASS_G[key]
        c = s.Center()
        pts.append((m, c.x, c.y, c.z))
    pts.append((bought.MASS_G["wires"], 0.0, -10.0, 30.0))
    pts.append((bought.MASS_G["strap"], BATTERY_XY[0], BATTERY_XY[1], DECK_TOP + BATTERY[2]))
    M = sum(p[0] for p in pts)
    com = [sum(p[0] * p[i] for p in pts) / M for i in (1, 2, 3)]
    wx = (WHEEL_X0 + WHEEL_X1) / 2
    tri = [(wx, 0.0), (-wx, 0.0), (0.0, CASTER_Y)]

    def edge_dist(p, a, b):
        ax, ay = b[0] - a[0], b[1] - a[1]
        return ((p[0] - a[0]) * ay - (p[1] - a[1]) * ax) / math.hypot(ax, ay)
    margins = [edge_dist(com[:2], tri[i], tri[(i + 1) % 3]) for i in range(3)]
    sign = 1 if margins[0] >= 0 else -1
    margins = [sign * m for m in margins]
    # share of the weight on the caster ball (lever along y)
    ball_share = com[1] / CASTER_Y
    res["estimates"] = dict(settings=f"PLA {PLA_DENSITY} g/cm3, {PERIMETER_T} mm perimeters/skins, {int(INFILL * 100)}% "
                                     f"infill, {FLOW_MM3_S} mm3/s average; volume-based, no slicer on this host",
                            parts=est, printed_g=round(total_g, 1), total_mass_g=round(M, 1),
                            com_mm=[round(v, 2) for v in com], support_triangle=tri,
                            com_margins_mm=[round(m, 2) for m in margins], ball_load_share=round(ball_share, 3))
    if min(margins) < COM_MARGIN:
        fail.append(f"centre of mass margin {min(margins):.1f} < {COM_MARGIN}")

    res["ok"] = not fail
    res["failures"] = fail
    out_name = "results.json" if not res["mutation"] else f"results-mutation-{res['mutation']}.json"
    with open(os.path.join(HERE, out_name), "w") as f:
        json.dump(res, f, indent=1)
    print("STL:", {k: (v["ok"], v["triangles"], v["bbox_max_dev"]) for k, v in st.items()})
    print("interference (all):", [(i["a"], i["b"], i["volume_mm3"], i["declared"]) for i in inter])
    print("screws:", [(r["screw"], {p: d["axis_offset"] for p, d in r["parts"].items()}) for r in sc])
    print("wheel samples", len(travel), "collisions", len(res["moving"]["wheel_collisions"]),
          "min distances", wclear, "ball", ball_clear)
    print("keep-outs", keep)
    print("envelope", env)
    print("estimates", json.dumps(res["estimates"]))
    print("RESULT", "PASS" if res["ok"] else "FAIL", fail)
    sys.exit(0 if res["ok"] else 1)


if __name__ == "__main__":
    main()
