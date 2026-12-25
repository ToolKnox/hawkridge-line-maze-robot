"""Export STL + STEP per printed part (print orientation, mm) and the assembly STEP (assembly frame).

Run: ../../../.tools/cq-venv/bin/python export.py   (from cad/)
Writes out/stl/*.stl, out/step/*.step, out/step/line-maze-robot-assembly.step, out/manifest.json
"""
import json
import os
import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from params import *
import assembly

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

# printed file -> (source part in the assembly, print orientation, quantity)
PRINTED = {
    "chassis": ("chassis", "deck top on the bed (upside down)", 1),
    "sensor-mount": ("sensor_mount", "arms and beam on the bed, legs up", 1),
    "caster-cap": ("caster_cap", "lip on the bed", 1),
    "motor-clamp": ("motor_clamp_R", "flat", 2),
}


def tight_bbox(shape):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape.wrapped, b, False, False)
    return list(b.Get())  # xmin, ymin, zmin, xmax, ymax, zmax


def to_print(name, shape):
    s = shape
    if name == "chassis":
        s = s.rotate((0, 0, 0), (1, 0, 0), 180)
    bb = tight_bbox(s)
    return s.translate((-(bb[0] + bb[3]) / 2, -(bb[1] + bb[4]) / 2, -bb[2]))


def printed_shapes(parts=None):
    parts = parts or {p["name"]: p for p in assembly.parts()}
    res = {}
    for fname, (src, orient, qty) in PRINTED.items():
        res[fname] = dict(shape=to_print(fname, parts[src]["shape"].val()), orient=orient, qty=qty)
    return res, parts


def main():
    os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "step"), exist_ok=True)
    res, parts = printed_shapes()
    man = {}
    for fname, r in res.items():
        s = r["shape"]
        stl = os.path.join(OUT, "stl", f"{fname}.stl")
        stp = os.path.join(OUT, "step", f"{fname}.step")
        cq.exporters.export(s, stl, tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(s, stp)
        bb = tight_bbox(s)
        man[fname] = dict(stl=os.path.relpath(stl, HERE), step=os.path.relpath(stp, HERE), orientation=r["orient"],
                          qty=r["qty"], bbox=[round(v, 4) for v in bb], volume_mm3=round(s.Volume(), 2),
                          area_mm2=round(s.Area(), 2))
    asm = cq.Assembly(name="line-maze-robot")
    for p in parts.values():
        asm.add(p["shape"], name=p["name"], color=cq.Color(*p["colour"]))
    asm.save(os.path.join(OUT, "step", "line-maze-robot-assembly.step"))
    man["_assembly"] = dict(step="out/step/line-maze-robot-assembly.step", parts=len(parts))
    with open(os.path.join(OUT, "manifest.json"), "w") as f:
        json.dump(man, f, indent=1)
    print(json.dumps(man, indent=1))


if __name__ == "__main__":
    main()
