"""Test maze for the line maze robot: layout drawing + expected left-hand-rule results (firmware test vectors).

Run: python3 cad/test_maze.py   -> docs/test-maze.json, docs/test-maze.svg
The maze is a grid of nodes CELL mm apart joined by straight tape lines; every corner is 90 degrees, as in the
CIRC and Manitoba LMA rules (docs/sources.md S13, S14). The goal is a solid black square at a line end.

Convention used for the expected path (also written into docs/firmware-spec.md section 6):
- the robot records a letter only at nodes where it had a choice (two or more exits ahead/left/right) and at dead
  ends (B); plain 90 degree corners are driven but not recorded;
- left-hand rule: left if possible, else straight, else right, else back (dead end);
- shortening: whenever the recorded path ends in x B y, the three letters are replaced by the single turn whose
  angle is angle(x) + 180 + angle(y) (mod 360), with S = 0, R = 90, B = 180, L = 270 degrees.
"""
import json
import os

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CELL = 180.0          # mm between nodes (CIRC grid 7.5 in = 190.5 mm; LMA 150 mm; 180 fits A1 poster board strips)
LINE = 19.0           # 3/4 in black electrical tape
GOAL = 100.0          # goal square side
COLS, ROWS = 5, 4

DIRS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
ORDER = ["N", "E", "S", "W"]
ANG = {"S": 0, "R": 90, "B": 180, "L": 270}
INV = {v: k for k, v in ANG.items()}

# edges between grid nodes (col, row): dead ends on both arms, one loop (2,1)-(3,1)-(3,2)-(3,3)-(2,3)-(2,2) that
# encloses neither start nor goal (CIRC: start and stop are not inside a loop)
EDGES = [
    ((2, 0), (2, 1)),                                                                  # start trunk
    ((2, 1), (1, 1)), ((1, 1), (0, 1)), ((0, 1), (0, 2)), ((0, 2), (0, 3)),          # left arm, dead end (0,3)
    ((1, 1), (1, 2)),                                                                  # short dead end (1,2)
    ((2, 1), (3, 1)), ((3, 1), (4, 1)), ((4, 1), (4, 0)),                              # right arm, dead end (4,0)
    ((2, 1), (2, 2)), ((2, 2), (2, 3)),                                                # centre up
    ((2, 3), (1, 3)),                                                                  # dead end (1,3)
    ((2, 3), (3, 3)), ((3, 3), (3, 2)), ((3, 2), (4, 2)), ((4, 2), (4, 3)),            # to the goal (4,3)
    ((3, 1), (3, 2)),                                                                  # closes the loop
]
START = (2, 0)        # the robot starts on the line below this node, heading N
START_HEADING = "N"
GOAL_NODE = (4, 3)    # goal square centred on this line end


def neighbours():
    nb = {}
    for a, b in EDGES:
        for p, q in ((a, b), (b, a)):
            d = (q[0] - p[0], q[1] - p[1])
            h = [k for k, v in DIRS.items() if v == d][0]
            nb.setdefault(p, {})[h] = q
    return nb


def turn(h, letter):
    i = ORDER.index(h)
    return ORDER[(i + {"S": 0, "R": 1, "B": 2, "L": 3}[letter]) % 4]


def rel_exits(nb, node, h):
    out = {}
    for letter in ("L", "S", "R"):
        nh = turn(h, letter)
        if nh in nb.get(node, {}):
            out[letter] = nh
    return out


def simplify(path):
    p = list(path)
    while len(p) >= 3 and p[-2] == "B":
        a = (ANG[p[-3]] + 180 + ANG[p[-1]]) % 360
        p = p[:-3] + [INV[a]]
    return p


def explore(nb, max_steps=200):
    """Left-hand rule from START. Returns the raw recorded letters, the shortened path and the node log."""
    node, h = START, START_HEADING
    raw, short, log = [], [], []
    for _ in range(max_steps):
        if node == GOAL_NODE:
            return raw, short, log
        ex = rel_exits(nb, node, h)
        if not ex:
            letter = "B"
            record = True
            nh = turn(h, "B")
        else:
            letter = next(k for k in ("L", "S", "R") if k in ex)
            nh = ex[letter]
            record = len(ex) >= 2
        if record:
            raw.append(letter)
            short = simplify(short + [letter])
        log.append(dict(node=list(node), heading=h, exits="".join(ex), choice=letter, recorded=record))
        node, h = nb[node][nh], nh
    raise RuntimeError("left-hand rule did not reach the goal")


def replay(nb, path):
    """Follow the shortened path: at every choice node take the next letter; corners are forced."""
    node, h, i, nodes = START, START_HEADING, 0, [list(START)]
    for _ in range(200):
        if node == GOAL_NODE:
            return i == len(path), nodes
        ex = rel_exits(nb, node, h)
        if len(ex) >= 2:
            letter = path[i]
            i += 1
        elif len(ex) == 1:
            letter = next(iter(ex))
        else:
            return False, nodes
        if letter not in ex:
            return False, nodes
        h = ex[letter]
        node = nb[node][h]
        nodes.append(list(node))
    return False, nodes


def svg(nb):
    m = 60.0
    W, H = (COLS - 1) * CELL + 2 * m + 120, (ROWS - 1) * CELL + 2 * m + 120
    sx = lambda c: m + 60 + c * CELL
    sy = lambda r: H - (m + 60 + r * CELL)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}" '
         f'viewBox="0 0 {W:.0f} {H:.0f}" font-family="Helvetica, Arial, sans-serif" font-size="18">',
         f'<rect width="{W:.0f}" height="{H:.0f}" fill="#ffffff"/>']
    for a, b in EDGES:
        o.append(f'<line x1="{sx(a[0])}" y1="{sy(a[1])}" x2="{sx(b[0])}" y2="{sy(b[1])}" stroke="#111" '
                 f'stroke-width="{LINE}" stroke-linecap="square"/>')
    # start stub and goal square
    o.append(f'<line x1="{sx(START[0])}" y1="{sy(START[1])}" x2="{sx(START[0])}" y2="{sy(START[1]) + 0.5 * CELL}" '
             f'stroke="#111" stroke-width="{LINE}"/>')
    gx, gy = sx(GOAL_NODE[0]), sy(GOAL_NODE[1])
    o.append(f'<rect x="{gx - GOAL / 2}" y="{gy - GOAL / 2}" width="{GOAL}" height="{GOAL}" fill="#111"/>')
    o.append(f'<text x="{sx(START[0]) + 20}" y="{sy(START[1]) + 0.45 * CELL}">START (robot heading up)</text>')
    o.append(f'<text x="{gx + GOAL / 2 + 8}" y="{gy + 8}">GOAL</text>')
    o.append(f'<text x="20" y="34">Test maze: {COLS} x {ROWS} nodes, {CELL:.0f} mm grid, {LINE:.0f} mm black tape, '
             f'{GOAL:.0f} mm goal square (not to scale).</text>')
    o.append("</svg>")
    return "\n".join(o)


def main():
    nb = neighbours()
    raw, short, log = explore(nb)
    ok, nodes = replay(nb, short)
    assert ok, "shortened path does not reach the goal"
    data = dict(cell_mm=CELL, line_mm=LINE, goal_mm=GOAL, cols=COLS, rows=ROWS, start=list(START),
                start_heading=START_HEADING, goal=list(GOAL_NODE), edges=[[list(a), list(b)] for a, b in EDGES],
                convention="record only at choice nodes and dead ends; left > straight > right > back; "
                           "xBy -> angle(x)+180+angle(y) mod 360 (S0 R90 B180 L270)",
                expected=dict(explore_recorded="".join(raw), shortened="".join(short), explore_log=log,
                              replay_nodes=nodes))
    os.makedirs(os.path.join(ROOT, "docs"), exist_ok=True)
    json.dump(data, open(os.path.join(ROOT, "docs", "test-maze.json"), "w"), indent=1)
    open(os.path.join(ROOT, "docs", "test-maze.svg"), "w").write(svg(nb))
    print("explore", "".join(raw), "-> shortened", "".join(short), "replay ok", ok, "nodes", len(nodes))


if __name__ == "__main__":
    main()
