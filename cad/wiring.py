"""Wiring diagram generator (our own SVG) + pin-map single source.

Run: python3 cad/wiring.py   -> docs/wiring.svg ; checks docs/firmware-spec.md pin table == PINS and the build guide
pin table == PINS (when those files exist). Exit code 1 on a mismatch.
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ESP32-S3-DevKitC-1 GPIO -> (signal, module, module pin)
PINS = {
    "GPIO1": ("LINE1", "Sensor bar", "OUT1 (leftmost)"),
    "GPIO2": ("LINE2", "Sensor bar", "OUT2"),
    "GPIO4": ("LINE3", "Sensor bar", "OUT3"),
    "GPIO5": ("LINE4", "Sensor bar", "OUT4"),
    "GPIO6": ("LINE5", "Sensor bar", "OUT5"),
    "GPIO7": ("LINE6", "Sensor bar", "OUT6"),
    "GPIO8": ("LINE7", "Sensor bar", "OUT7"),
    "GPIO9": ("LINE8", "Sensor bar", "OUT8 (rightmost)"),
    "GPIO10": ("VBAT", "Battery divider", "mid-point of 33k / 10k"),
    "GPIO11": ("AIN1", "Motor driver", "AIN1"),
    "GPIO12": ("AIN2", "Motor driver", "AIN2"),
    "GPIO13": ("PWMA", "Motor driver", "PWMA"),
    "GPIO14": ("STBY", "Motor driver", "STBY"),
    "GPIO15": ("BIN1", "Motor driver", "BIN1"),
    "GPIO16": ("BIN2", "Motor driver", "BIN2"),
    "GPIO17": ("PWMB", "Motor driver", "PWMB"),
    "GPIO18": ("LEDON", "Sensor bar", "LEDON"),
    "GPIO21": ("START", "Start button", "NO contact (other contact to GND)"),
    "GPIO40": ("MODE", "Mode button", "NO contact (other contact to GND)"),
    "GPIO38": ("RGB", "on-board RGB LED", "-"),
}
POWER = [
    ("Battery SM-2P plug (+ / -)", "2S BMS", "B+ / B- (through the mating SM-2P lead)"),
    ("Battery XH-3P balance lead, middle wire", "2S BMS", "BM (through the mating XH-3P lead)"),
    ("2S BMS P+", "Rocker switch", "in"),
    ("2S BMS P-", "all modules", "GND (common ground; never battery - directly)"),
    ("Rocker switch out (VBAT_SW)", "Motor driver", "VM"),
    ("Rocker switch out (VBAT_SW)", "Buck converter", "IN+"),
    ("Rocker switch out (VBAT_SW)", "Battery divider", "top of 33k (to GPIO10)"),
    ("Buck OUT+ (set to 5.0 V)", "Schottky diode 1N5819", "anode; cathode to ESP32 5V pin"),
    ("ESP32 3V3", "Sensor bar VCC (3.3 V bypass pins shorted), motor driver VCC", "VCC"),
    ("Motor driver AO1 / AO2", "Left motor", "terminals"),
    ("Motor driver BO1 / BO2", "Right motor", "terminals"),
]
ORDER = ["GPIO1", "GPIO2", "GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO8", "GPIO9", "GPIO10", "GPIO18",
         "GPIO21", "GPIO40", "GPIO38", "GPIO11", "GPIO12", "GPIO13", "GPIO14", "GPIO15", "GPIO16", "GPIO17"]


def check_spec():
    spec = open(os.path.join(ROOT, "docs", "firmware-spec.md"), encoding="utf-8").read()
    rows = re.findall(r"^\|\s*(GPIO\d+)\s*\|\s*`?(\w+)`?\s*\|", spec, re.M)
    got = {p: s for p, s in rows}
    want = {p: v[0] for p, v in PINS.items()}
    if got != want:
        print("PIN MAP MISMATCH spec vs wiring.py", sorted(set(got.items()) ^ set(want.items())))
        return False
    print("pin map: firmware-spec.md == wiring.py (", len(want), "pins )")
    return True


def check_guide():
    guide = open(os.path.join(ROOT, "docs", "build-guide.md"), encoding="utf-8").read()
    rows = dict(re.findall(r"^\|\s*(GPIO\d+)\s*\|\s*([^|]+)\|", guide, re.M))
    key = {"Sensor bar": lambda s, mp: "sensor bar " + mp.split(" ")[0],
           "Motor driver": lambda s, mp: "driver " + mp,
           "Battery divider": lambda s, mp: "divider",
           "Start button": lambda s, mp: "start button", "Mode button": lambda s, mp: "mode button"}
    bad = []
    for pin, (sig, mod, mp) in PINS.items():
        if mod == "on-board RGB LED":
            continue
        want = key[mod](sig, mp)
        if want not in rows.get(pin, ""):
            bad.append((pin, want, rows.get(pin)))
    extra = sorted(set(rows) - set(PINS))
    print("guide pin table:", "OK" if not bad and not extra else (bad, extra))
    return not bad and not extra


def svg():
    W, H = 1320, 940
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
         'font-family="Helvetica, Arial, sans-serif" font-size="13">',
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>']

    def box(x, y, w, h, title, fill):
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="#333" stroke-width="1.5"/>')
        o.append(f'<text x="{x + w / 2}" y="{y + 20}" text-anchor="middle" font-weight="bold">{title}</text>')

    def wire(x1, y1, x2, y2, col, mx):
        o.append(f'<path d="M{x1},{y1} H{mx} V{y2} H{x2}" fill="none" stroke="{col}" stroke-width="2.2"/>')
        o.append(f'<circle cx="{x1}" cy="{y1}" r="3.5" fill="{col}"/><circle cx="{x2}" cy="{y2}" r="3.5" fill="{col}"/>')

    # ESP32 in the middle
    ex, ey, ew, eh = 500, 110, 230, 660
    box(ex, ey, ew, eh, "ESP32-S3-DevKitC-1", "#e3f1f6")
    pin_y = {}
    left = [p for p in ORDER if PINS[p][1] in ("Sensor bar", "Battery divider", "Start button", "Mode button",
                                                "on-board RGB LED")]
    right = [p for p in ORDER if PINS[p][1] == "Motor driver"]
    for i, p in enumerate(left):
        y = ey + 55 + i * 30
        pin_y[p] = y
        o.append(f'<text x="{ex + 8}" y="{y + 4}">{p} {PINS[p][0]}</text>')
    for i, p in enumerate(right):
        y = ey + 55 + i * 30
        pin_y[p] = y
        o.append(f'<text x="{ex + ew - 8}" y="{y + 4}" text-anchor="end">{PINS[p][0]} {p}</text>')
    for lbl, y in (("5V (from diode)", ey + eh - 70), ("3V3 (out)", ey + eh - 45), ("GND", ey + eh - 20)):
        o.append(f'<text x="{ex + ew / 2}" y="{y + 4}" text-anchor="middle">{lbl}</text>')

    # sensor bar (left)
    sx, sy, sw, sh = 60, 100, 250, 330
    box(sx, sy, sw, sh, "8-channel analog sensor bar", "#f6e1e1")
    bar = [p for p in left if PINS[p][1] == "Sensor bar"]
    for i, p in enumerate(bar):
        y = sy + 50 + i * 30
        o.append(f'<text x="{sx + 10}" y="{y + 4}">{PINS[p][2]}</text>')
        wire(sx + sw, y, ex, pin_y[p], "#a01d1d", mx=330 + 15 * i)
    o.append(f'<text x="{sx + 10}" y="{sy + sh - 12}" font-size="12">VCC 3.3 V (bypass pins shorted), GND</text>')

    # divider + buttons (left lower)
    box(60, 460, 250, 90, "Battery divider", "#eeeeee")
    o.append('<text x="70" y="500">VBAT_SW - 33k - GPIO10 - 10k - GND</text>')
    o.append('<text x="70" y="522">8.4 V full gives 1.95 V at GPIO10</text>')
    wire(310, 512, ex, pin_y["GPIO10"], "#555555", mx=470)
    box(60, 575, 250, 60, "Start button", "#e2f4e3")
    wire(310, 610, ex, pin_y["GPIO21"], "#2a7a2a", mx=455)
    box(60, 650, 250, 60, "Mode button", "#fff4cc")
    wire(310, 685, ex, pin_y["GPIO40"], "#a07800", mx=440)
    o.append('<text x="70" y="728" font-size="12">Buttons: other contact to GND (internal pull-ups)</text>')

    # driver (right)
    dx, dy, dw, dh = 900, 110, 260, 330
    box(dx, dy, dw, dh, "Dual motor driver (TB6612FNG)", "#f3e3f0")
    for i, p in enumerate(right):
        y = dy + 50 + i * 30
        o.append(f'<text x="{dx + 10}" y="{y + 4}">{PINS[p][2]}</text>')
        wire(ex + ew, pin_y[p], dx, y, "#7a2a8a", mx=770 + 15 * i)
    for i, s in enumerate(["VM: VBAT_SW", "VCC: 3V3", "GND", "AO1/AO2: left motor", "BO1/BO2: right motor"]):
        o.append(f'<text x="{dx + dw - 10}" y="{dy + 50 + i * 30 + 4}" text-anchor="end">{s}</text>')

    # power path (bottom)
    py = 850
    box(20, py - 45, 170, 90, "2S 7.4 V Li-ion pack", "#dddddd")
    o.append(f'<text x="28" y="{py + 8}" font-size="11">SM-2P + XH-3P leads,</text>')
    o.append(f'<text x="28" y="{py + 24}" font-size="11">never soldered to the pack</text>')
    box(205, py - 45, 140, 90, "2S BMS", "#cfe0f5")
    o.append(f'<text x="213" y="{py + 8}" font-size="11">B+ B- from SM-2P</text>')
    o.append(f'<text x="213" y="{py + 24}" font-size="11">BM from XH-3P middle</text>')
    o.append(f'<text x="213" y="{py + 40}" font-size="11">P- = common GND</text>')
    box(360, py - 45, 150, 90, "Rocker switch", "#f6d0d0")
    o.append(f'<text x="368" y="{py + 24}" font-size="11">in: BMS P+</text>')
    box(560, py - 45, 170, 90, "Buck 5.0 V (MP1584EN)", "#d8eedf")
    box(780, py - 45, 160, 90, "Diode 1N5819", "#eeeeee")
    o.append(f'<path d="M190,{py - 10} H205" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M190,{py + 10} H205" stroke="#555555" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M345,{py} H360" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M510,{py} H560" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M730,{py} H780" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M940,{py} H990 V{ey + eh - 70} H{ex + ew}" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<text x="996" y="{ey + eh - 50}" font-size="11" fill="#c00000">to ESP32 5V</text>')
    o.append(f'<path d="M535,{py} V{py - 70} H1200 V{dy + 50} H{dx + dw}" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<text x="1195" y="{py - 78}" text-anchor="end" font-size="11" fill="#c00000">VBAT_SW to driver VM and to the divider top</text>')
    o.append('<text x="30" y="40" font-size="20" font-weight="bold">Line maze robot - wiring</text>')
    o.append('<text x="30" y="64" font-size="12">Pin map is the single source for firmware-spec.md and the build guide. '
             'All grounds meet at the ESP32 GND. No mains anywhere. Flash with the battery switch off.</text>')
    o.append("</svg>")
    path = os.path.join(ROOT, "docs", "wiring.svg")
    open(path, "w").write("\n".join(o))
    print("wrote", path)


if __name__ == "__main__":
    svg()
    ok = True
    if os.path.exists(os.path.join(ROOT, "docs", "build-guide.md")):
        ok &= check_guide()
    if os.path.exists(os.path.join(ROOT, "docs", "firmware-spec.md")):
        ok &= check_spec()
    sys.exit(0 if ok else 1)
