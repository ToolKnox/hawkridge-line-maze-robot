"""Renders (no paid tools): own z-buffer rasteriser on the CadQuery tessellation, flat + Lambert shading.

Run from cad/:  ../../../.tools/cq-venv/bin/python render.py
Writes ../renders/cover.png, exploded.png, detail-*.png (no text overlay).
"""
import math
import os
import sys
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from params import *  # noqa
import assembly  # noqa
from geom import box  # noqa

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "renders")
W, H, SS = 1600, 1200, 2


def tess(shape, tol=0.05):
    vs, ts = shape.tessellate(tol, 0.2)
    V = np.array([(v.x, v.y, v.z) for v in vs], dtype=np.float64)
    T = np.array(ts, dtype=np.int64)
    return V, T


def look_at(eye, target, up=(0, 0, 1)):
    eye, target, up = map(lambda a: np.array(a, float), (eye, target, up))
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return eye, r, u, f


def render(meshes, eye, target, fov=30.0, fname="x.png", bg_top=(0.97, 0.97, 0.98), bg_bot=(0.82, 0.84, 0.87),
           light=(-0.4, -0.6, 1.0), up=(0, 0, 1)):
    w, h = W * SS, H * SS
    eye, r, u, f = look_at(eye, target, up)
    L = np.array(light, float); L /= np.linalg.norm(L)
    zbuf = np.full((h, w), np.inf)
    img = np.zeros((h, w, 3))
    t = np.linspace(0, 1, h)[:, None]
    img[:] = (np.array(bg_top) * (1 - t) + np.array(bg_bot) * t)[:, None, :]
    fl = 0.5 * h / math.tan(math.radians(fov) / 2)
    for V, T, col in meshes:
        rel = V - eye
        xc, yc, zc = rel @ r, rel @ u, rel @ f
        sx = w / 2 + fl * xc / zc
        sy = h / 2 - fl * yc / zc
        P = V[T]
        n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
        nn = np.linalg.norm(n, axis=1); nn[nn == 0] = 1
        n /= nn[:, None]
        view = P.mean(axis=1) - eye
        facing = np.einsum("ij,ij->i", n, view) < 0
        n[~facing] *= -1
        shade = 0.35 + 0.65 * np.clip(n @ L, 0, 1) + 0.12 * np.clip(n @ np.array([0.5, 0.3, 0.2]), 0, 1)
        cols = np.clip(np.array(col)[None, :] * shade[:, None], 0, 1)
        for k in range(len(T)):
            i0, i1, i2 = T[k]
            xs = np.array([sx[i0], sx[i1], sx[i2]]); ys = np.array([sy[i0], sy[i1], sy[i2]])
            zs = np.array([zc[i0], zc[i1], zc[i2]])
            if (zs <= 1).any():
                continue
            x0, x1 = max(int(xs.min()), 0), min(int(xs.max()) + 1, w - 1)
            y0, y1 = max(int(ys.min()), 0), min(int(ys.max()) + 1, h - 1)
            if x0 > x1 or y0 > y1:
                continue
            den = (ys[1] - ys[2]) * (xs[0] - xs[2]) + (xs[2] - xs[1]) * (ys[0] - ys[2])
            if abs(den) < 1e-9:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            a = ((ys[1] - ys[2]) * (gx - xs[2]) + (xs[2] - xs[1]) * (gy - ys[2])) / den
            b = ((ys[2] - ys[0]) * (gx - xs[2]) + (xs[0] - xs[2]) * (gy - ys[2])) / den
            c = 1 - a - b
            m = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6)
            if not m.any():
                continue
            zinv = a / zs[0] + b / zs[1] + c / zs[2]
            z = 1.0 / np.where(zinv > 0, zinv, 1e-9)
            sub = zbuf[y0:y1 + 1, x0:x1 + 1]
            upd = m & (z < sub)
            sub[upd] = z[upd]
            img[y0:y1 + 1, x0:x1 + 1][upd] = cols[k]
    zf = np.where(np.isinf(zbuf), 1e6, zbuf)
    edge = np.zeros_like(zf, bool)
    rel = 0.015
    edge[1:, :] |= np.abs(zf[1:, :] - zf[:-1, :]) > rel * np.minimum(zf[1:, :], zf[:-1, :])
    edge[:, 1:] |= np.abs(zf[:, 1:] - zf[:, :-1]) > rel * np.minimum(zf[:, 1:], zf[:, :-1])
    img[edge] *= 0.35
    im = Image.fromarray((np.clip(img, 0, 1) * 255).astype(np.uint8)).resize((W, H), Image.LANCZOS)
    os.makedirs(OUT, exist_ok=True)
    p = os.path.join(OUT, fname)
    im.save(p, optimize=True)
    print("wrote", p)


EXPLODE = [
    (("battery", "esp32", "driver", "buck", "rocker", "button_", "screw_leg"), (0, 0, 40)),
    (("screw_leg",), (0, 0, 25)),
    (("sensor_mount", "sensor_bar", "screw_bar", "nut_bar", "insert_leg"), (0, 30, -30)),
    (("sensor_bar", "screw_bar"), (0, 8, -16)),
    (("nut_bar_top",), (0, 0, 10)),
    (("screw_bar",), (0, 0, -10)),
    (("caster_cap", "screw_cap", "ball"), (0, -10, -45)),
    (("ball",), (0, 0, 20)),
    (("screw_cap",), (0, 0, -18)),
    (("motor_clamp", "screw_clamp"), (0, 0, -26)),
    (("screw_clamp",), (0, 0, -14)),
    (("motor_R", "shaft_R", "wheel_R"), (0, 0, -10)), (("motor_L", "shaft_L", "wheel_L"), (0, 0, -10)),
    (("wheel_R",), (26, 0, 0)), (("wheel_L",), (-26, 0, 0)),
]

# floor sheet (not used: the rasteriser skips triangles that reach behind the camera)
FLOOR_COL = (0.94, 0.94, 0.92)
TAPE_COL = (0.05, 0.05, 0.06)


def floor_meshes():
    f = box(-700, 700, -700, 700, -1.0, -0.02).val()
    t = box(-LINE_W / 2, LINE_W / 2, -700, 700, -0.02, 0.0).val()
    t2 = box(-700, -LINE_W / 2, 120 - LINE_W / 2, 120 + LINE_W / 2, -0.02, 0.0).val()
    return [(*tess(f, 0.5), FLOOR_COL), (*tess(t, 0.5), TAPE_COL), (*tess(t2, 0.5), TAPE_COL)]


def offset(name):
    o = np.zeros(3)
    for prefixes, d in EXPLODE:
        if name.startswith(prefixes):
            o += np.array(d, float)
    return o


def main():
    P = assembly.parts()
    mesh = {p["name"]: (tess(p["shape"].val()), p["colour"]) for p in P}

    def sel(names=None, skip=(), explode=False):
        out = []
        for n, ((V, T), col) in mesh.items():
            if names is not None and not n.startswith(tuple(names)):
                continue
            if n.startswith(tuple(skip)):
                continue
            out.append((V + (offset(n) if explode else 0), T, col))
        return out

    only = sys.argv[1:]
    jobs = {
        "cover": lambda: render(sel(), eye=(-230, 260, 170), target=(0, -14, 20), fov=22,
                                fname="cover.png"),
        "exploded": lambda: render(sel(explode=True), eye=(-300, 330, 210), target=(0, 0, 20), fov=26,
                                   fname="exploded.png"),
        # underside: sensor bar on its mount, motors under the clamps, caster
        "underside": lambda: render(sel(), eye=(-150, 190, -200), target=(0, -14, 15), fov=27,
                                    fname="detail-underside.png", light=(-0.3, 0.4, -1.0)),
        # sensor bar clamp, seen from the front below
        "sensor": lambda: render(sel(skip=("battery",)), eye=(150, 190, -45), target=(15, 30, 10), fov=30,
                                 fname="detail-sensor-bar.png", light=(0.2, 0.6, -0.8)),
        # top deck
        "top": lambda: render(sel(), eye=(30, -120, 260), target=(0, -10, 40), fov=33, fname="detail-top-deck.png"),
        # side profile: ground contacts and sensor height
        "side": lambda: render(sel(), eye=(380, -5, 22), target=(0, -14, 24), fov=21, fname="detail-side.png"),
    }
    for k, fn in jobs.items():
        if not only or k in only:
            fn()


if __name__ == "__main__":
    main()
