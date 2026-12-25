// Host unit tests for maze_logic.h (docs/firmware-spec.md section 10). Native build, no board.
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// Includes a 2-D world simulator: the test maze of docs/test-maze.json drawn as 19 mm tape rectangles, a
// differential-drive robot (91 mm track, 5 mm/s per % of duty_max) and the eight bar channels sampled over a 4 mm spot.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <vector>
#include "maze_logic.h"

#ifndef MAZE_JSON
#define MAZE_JSON "../../docs/test-maze.json"
#endif

using namespace lm;

static int g_checks = 0, g_fails = 0;
#define CHECK(c)                                                  \
  do {                                                            \
    g_checks++;                                                   \
    if (!(c)) {                                                   \
      g_fails++;                                                  \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);         \
    }                                                             \
  } while (0)
#define CHECK_STR(a, b)                                                                       \
  do {                                                                                        \
    g_checks++;                                                                               \
    std::string _a = (a), _b = (b);                                                           \
    if (_a != _b) {                                                                           \
      g_fails++;                                                                              \
      printf("FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__, _a.c_str(), _b.c_str()); \
    }                                                                                         \
  } while (0)

static const uint16_t WHITE_MV = 300, BLACK_MV = 2800;
static uint16_t pinMvFor(uint32_t packMv) { return (uint16_t)((packMv * VBAT_DIV_DEN + VBAT_DIV_NUM - 1) / VBAT_DIV_NUM); }

static Calibration goodCal() {
  Calibration c;
  for (int i = 0; i < 8; i++) { c.mn[i] = WHITE_MV; c.mx[i] = BLACK_MV; }
  c.valid = true;
  return c;
}

// ---------------------------------------------------------------------------------------------------------------
// Bench: robot + static sensor frames, ticked every LOOP_MS.
struct Bench {
  Robot r;
  Inputs in;
  Outputs out;
  uint32_t t;
  std::string replies, events;
  explicit Bench(uint32_t t0 = 1000, uint32_t packMv = 7400, bool cal = true) : t(t0) {
    memset(&in, 0, sizeof(in));
    memset(&out, 0, sizeof(out));
    in.vbatPinMv = pinMvFor(packMv);
    frame("00011000");
    r.begin(t);
    if (cal) r.loadCalibration(goodCal());
    tick();  // first battery sample (duty_max is 0 until then)
  }
  void frame(const char* f) { for (int i = 0; i < 8; i++) in.raw[i] = f[i] == '1' ? BLACK_MV : WHITE_MV; }
  void tick() {
    out = r.tick(t, in);
    if (r.event()) { events += r.event(); events += "\n"; r.clearEvent(); }
    t += LOOP_MS;
  }
  void run(uint32_t ms) { for (uint32_t e = 0; e < ms; e += LOOP_MS) tick(); }
  std::string cmd(const char* line, Source s = SRC_CONSOLE) {
    std::string rep = r.command(line, s);
    r.clearReply();
    return rep;
  }
  std::string console(const char* line) {
    for (const char* p = line; *p; p++) r.feed(*p);
    r.feed('\n');
    std::string rep = r.reply() ? r.reply() : "";
    r.clearReply();
    return rep;
  }
  void press(uint32_t ms) { in.startPressed = true; run(ms); in.startPressed = false; run(60); }
  bool motorsOff() const { return out.dutyL == 0 && out.dutyR == 0 && !out.stby; }
};
static void startRun(Bench& b, const char* mode);

// ---------------------------------------------------------------------------------------------------------------
// Test maze from docs/test-maze.json (tiny scanner for that file's layout).
struct MazeFile {
  double cell = 0, line = 0, goalSide = 0;
  int start[2] = {0, 0}, goal[2] = {0, 0};
  std::string startHeading, recorded, shortened;
  std::vector<int> edges;  // ax ay bx by ...
  std::vector<std::string> logExits, logChoice;
  std::vector<bool> logRecorded;
  std::vector<int> replay;  // x y ...
  bool ok = false;
};

static std::string slurp(const char* path) {
  FILE* f = fopen(path, "rb");
  if (!f) return "";
  std::string s;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof(buf), f)) > 0) s.append(buf, n);
  fclose(f);
  return s;
}
static size_t after(const std::string& s, const char* key, size_t from = 0) {
  size_t p = s.find(key, from);
  return p == std::string::npos ? p : p + strlen(key);
}
static std::vector<int> intsIn(const std::string& s, size_t p) {  // the bracketed list starting at the next '['
  std::vector<int> v;
  p = s.find('[', p);
  int depth = 0;
  for (; p < s.size(); p++) {
    char c = s[p];
    if (c == '[') depth++;
    else if (c == ']') { if (--depth == 0) break; }
    else if ((c >= '0' && c <= '9') || c == '-') { v.push_back((int)strtol(s.c_str() + p, 0, 10)); while (p + 1 < s.size() && s[p + 1] >= '0' && s[p + 1] <= '9') p++; }
  }
  return v;
}
static std::string strAt(const std::string& s, size_t p) {  // next quoted string at or after p
  size_t a = s.find('"', p), b = s.find('"', a + 1);
  return s.substr(a + 1, b - a - 1);
}
static double numAt(const std::string& s, size_t p) { return strtod(s.c_str() + p, 0); }

static MazeFile loadMaze(const char* path) {
  MazeFile m;
  std::string s = slurp(path);
  if (s.empty()) return m;
  m.cell = numAt(s, after(s, "\"cell_mm\":"));
  m.line = numAt(s, after(s, "\"line_mm\":"));
  m.goalSide = numAt(s, after(s, "\"goal_mm\":"));
  std::vector<int> st = intsIn(s, after(s, "\"start\":")), gl = intsIn(s, after(s, "\"goal\":"));
  m.start[0] = st[0]; m.start[1] = st[1]; m.goal[0] = gl[0]; m.goal[1] = gl[1];
  m.startHeading = strAt(s, after(s, "\"start_heading\":"));
  m.edges = intsIn(s, after(s, "\"edges\":"));
  m.recorded = strAt(s, after(s, "\"explore_recorded\":"));
  m.shortened = strAt(s, after(s, "\"shortened\":"));
  size_t end = s.find("\"replay_nodes\"");
  for (size_t p = after(s, "\"explore_log\":"); ; ) {
    size_t e = after(s, "\"exits\":", p);
    if (e == std::string::npos || e > end) break;
    m.logExits.push_back(strAt(s, e));
    size_t c = after(s, "\"choice\":", e);
    m.logChoice.push_back(strAt(s, c));
    size_t r = after(s, "\"recorded\":", c);
    m.logRecorded.push_back(s.compare(r, 5, " true") == 0 || s.compare(r, 4, "true") == 0);
    p = r;
  }
  m.replay = intsIn(s, after(s, "\"replay_nodes\":"));
  m.ok = m.cell > 0 && !m.edges.empty() && !m.recorded.empty() && !m.logExits.empty();
  return m;
}

// ---------------------------------------------------------------------------------------------------------------
// 2-D world: tape rectangles, differential-drive kinematics, bar channel sampling.
struct Rect { double x0, y0, x1, y1; };
struct World {
  std::vector<Rect> tape;
  double x = 0, y = 0, phi = 0;  // axle centre (mm), heading (rad, 0 = +x, CCW positive)
  double track = 91.0, mmPerPct = 5.0, sensorAhead = 45.0, pitch = 9.525;
  std::vector<std::pair<int, int>> visits;
  double cell = 180;

  void addLine(double ax, double ay, double bx, double by, double w) {
    double h = w / 2;
    tape.push_back({fmin(ax, bx) - h, fmin(ay, by) - h, fmax(ax, bx) + h, fmax(ay, by) + h});
  }
  void addSquare(double cx, double cy, double side) {
    tape.push_back({cx - side / 2, cy - side / 2, cx + side / 2, cy + side / 2});
  }
  bool black(double px, double py) const {
    for (const Rect& r : tape)
      if (px >= r.x0 && px <= r.x1 && py >= r.y0 && py <= r.y1) return true;
    return false;
  }
  // Channel i (0 = robot's left) coverage 0..1 over a 4 x 4 mm spot.
  double coverage(int i) const {
    double cx = x + sensorAhead * cos(phi), cy = y + sensorAhead * sin(phi);
    double rx = sin(phi), ry = -cos(phi);  // robot's right
    double off = (i - 3.5) * pitch;
    double px = cx + off * rx, py = cy + off * ry;
    int hit = 0, n = 0;
    for (int a = -2; a <= 2; a++)
      for (int b = -2; b <= 2; b++) {
        double sx = px + a * 1.0 * rx + b * 1.0 * cos(phi), sy = py + a * 1.0 * ry + b * 1.0 * sin(phi);
        hit += black(sx, sy) ? 1 : 0; n++;
      }
    return (double)hit / n;
  }
  void sense(Inputs& in) const {
    for (int i = 0; i < 8; i++) in.raw[i] = (uint16_t)(WHITE_MV + coverage(i) * (BLACK_MV - WHITE_MV) + 0.5);
  }
  void move(const Outputs& o, uint16_t dutyMax, double dt) {
    double pl = 0, pr = 0;
    if (o.stby && dutyMax > 0 && !o.brakeL) pl = 100.0 * o.dutyL / dutyMax;
    if (o.stby && dutyMax > 0 && !o.brakeR) pr = 100.0 * o.dutyR / dutyMax;
    double vl = pl * mmPerPct, vr = pr * mmPerPct;
    double v = (vl + vr) / 2, w = (vr - vl) / track;
    x += v * cos(phi) * dt; y += v * sin(phi) * dt; phi += w * dt;
    int nx = (int)floor(x / cell + 0.5), ny = (int)floor(y / cell + 0.5);
    if (hypot(x - nx * cell, y - ny * cell) < 25 && (visits.empty() || visits.back() != std::make_pair(nx, ny)))
      visits.push_back(std::make_pair(nx, ny));
  }
};

static World mazeWorld(const MazeFile& m) {
  World w;
  w.cell = m.cell;
  for (size_t i = 0; i + 3 < m.edges.size(); i += 4)
    w.addLine(m.edges[i] * m.cell, m.edges[i + 1] * m.cell, m.edges[i + 2] * m.cell, m.edges[i + 3] * m.cell, m.line);
  double sx = m.start[0] * m.cell, sy = m.start[1] * m.cell;
  w.addLine(sx, sy, sx, sy - 220, m.line);  // start lead below the start node (heading N)
  w.addSquare(m.goal[0] * m.cell, m.goal[1] * m.cell, m.goalSide);
  w.x = sx; w.y = sy - 150; w.phi = M_PI / 2;
  return w;
}

// Robot in a world: press START, run until it stops or time runs out.
struct WorldRun {
  Bench b;
  World w;
  explicit WorldRun(const World& world, uint32_t t0 = 1000) : b(t0), w(world) { w.sense(b.in); }
  void step() {
    w.sense(b.in);
    b.tick();
    w.move(b.out, b.r.dutyMax(), LOOP_MS / 1000.0);
  }
  State runUntilEnd(uint32_t maxMs) {
    b.in.startPressed = true;
    for (int i = 0; i < 40; i++) step();
    b.in.startPressed = false;
    for (uint32_t e = 0; e < maxMs; e += LOOP_MS) {
      step();
      State s = b.r.state();
      if (s == GOAL || s == LOST || s == STOPPED || s == LOW_BATT) return s;
    }
    return b.r.state();
  }
};

static std::string exitsStr(uint8_t e) {
  std::string s;
  if (e & EX_L) s += 'L';
  if (e & EX_S) s += 'S';
  if (e & EX_R) s += 'R';
  return s;
}

// ===============================================================================================================
static void test_helpers() {
  CHECK(pinToVbatMv(1721) == 7400);
  CHECK(dutyMaxForMv(6400) == 959);
  CHECK(dutyMaxForMv(7400) == 829);
  CHECK(dutyMaxForMv(8400) == 730);
  CHECK(dutyMaxForMv(6000) == 1023);
  CHECK(dutyMaxForMv(4000) == 1023);  // 4.0 V: capped at full scale (USB bench supply would never reach it)
  CHECK(dutyMaxForMv(3999) == 0);
  CHECK(dutyMaxForMv(0) == 0);
  CHECK(pctToDuty(100, 829) == 829);
  CHECK(pctToDuty(-50, 829) == -415);
  CHECK(pctToDuty(150, 800) == 800);
  CHECK(pctToDuty(-150, 800) == -800);
  CHECK(pctToDuty(0.4f, 1000) == 4);
  CHECK(normalise(300, 300, 2800) == 0);
  CHECK(normalise(2800, 300, 2800) == 1000);
  CHECK(normalise(1550, 300, 2800) == 500);
  CHECK(normalise(100, 300, 2800) == 0);
  CHECK(normalise(3000, 300, 2800) == 1000);
  CHECK(normalise(1000, 500, 500) == 0);
  int16_t n[8] = {0, 0, 0, 1000, 1000, 0, 0, 0};
  int32_t pos = -5;
  CHECK(linePosition(n, pos) && pos == 3500);
  int16_t n2[8] = {1000, 0, 0, 0, 0, 0, 0, 0};
  CHECK(linePosition(n2, pos) && pos == 0);
  int16_t n3[8] = {0, 0, 0, 0, 0, 0, 0, 1000};
  CHECK(linePosition(n3, pos) && pos == 7000);
  int16_t n4[8] = {49, 0, 0, 0, 0, 0, 0, 49};  // below NOISE_TH: no line, pos unchanged
  pos = 1234;
  CHECK(!linePosition(n4, pos) && pos == 1234);
  int16_t n5[8] = {0, 0, 500, 1000, 0, 0, 0, 0};
  CHECK(linePosition(n5, pos) && pos == 2666);
  CHECK(leftHand(EX_L | EX_S | EX_R) == 'L');
  CHECK(leftHand(EX_S | EX_R) == 'S');
  CHECK(leftHand(EX_R) == 'R');
  CHECK(leftHand(0) == 'B');
}

static void test_shortening() {
  const char L[4] = {'L', 'S', 'R', 'B'};
  const int A[4] = {270, 0, 90, 180};
  int checked = 0;
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      for (int k = 0; k < 4; k++) {
        char p[8] = {L[i], L[j], L[k], 0};
        uint8_t len = 3;
        shortenTail(p, len);
        if (L[j] == 'B') {
          int a = (A[i] + 180 + A[k]) % 360;
          char want = a == 0 ? 'S' : a == 90 ? 'R' : a == 180 ? 'B' : 'L';
          CHECK(len == 1 && p[0] == want);
        } else {
          CHECK(len == 3 && p[0] == L[i] && p[1] == L[j] && p[2] == L[k]);
        }
        checked++;
      }
  CHECK(checked == 64);
  // spot values of the angle rule
  char a[] = "LBL"; uint8_t la = 3; shortenTail(a, la); CHECK_STR(a, "S");
  char b[] = "LBS"; uint8_t lb = 3; shortenTail(b, lb); CHECK_STR(b, "R");
  char c[] = "SBL"; uint8_t lc = 3; shortenTail(c, lc); CHECK_STR(c, "R");
  char d[] = "RBL"; uint8_t ld = 3; shortenTail(d, ld); CHECK_STR(d, "B");
  char e[] = "SBS"; uint8_t le = 3; shortenTail(e, le); CHECK_STR(e, "B");
  char f[] = "LBR"; uint8_t lf = 3; shortenTail(f, lf); CHECK_STR(f, "B");
  // chained: a replacement can leave x B y at the tail again ("SBLBL" -> "SBS" -> "B")
  char g[] = "SBLBL"; uint8_t lg = 5;
  shortenTail(g, lg);
  CHECK_STR(g, "B");
  // incremental recording of the test maze explore sequence
  MazeFile m = loadMaze(MAZE_JSON);
  CHECK(m.ok);
  char p[MAZE_PATH_MAX + 1];
  uint8_t len = 0;
  for (char ch : m.recorded) { p[len++] = ch; shortenTail(p, len); }
  CHECK_STR(m.recorded, "LSBLBLLLBSL");
  CHECK_STR(p, m.shortened);
  CHECK_STR(p, "SRL");
}

static void feedAll(JunctionClassifier& c, const char* f, int count) {
  bool b[8];
  for (int i = 0; i < 8; i++) b[i] = f[i] == '1';
  for (int i = 0; i < count; i++) c.frame(b);
}
static uint8_t endExits(JunctionClassifier& c, const char* f, bool* goal) {
  bool b[8];
  for (int i = 0; i < 8; i++) b[i] = f[i] == '1';
  *goal = c.goal(b);
  return c.exits(b);
}

static void test_classifier() {
  JunctionClassifier c;
  bool goal;
  // left branch + straight (inch frames: crossing line with the branch, then the line ahead)
  c.reset(); feedAll(c, "11111000", 60); feedAll(c, "00011000", 90);
  CHECK(endExits(c, "00011000", &goal) == (EX_L | EX_S) && !goal);
  // left corner: no line ahead at the end
  c.reset(); feedAll(c, "11111000", 60); feedAll(c, "00000000", 90);
  CHECK(endExits(c, "00000000", &goal) == EX_L && !goal);
  // right corner
  c.reset(); feedAll(c, "00011111", 60); feedAll(c, "00000000", 90);
  CHECK(endExits(c, "00000000", &goal) == EX_R && !goal);
  // T (left + right, no straight)
  c.reset(); feedAll(c, "11111111", 60); feedAll(c, "00000000", 90);
  CHECK(endExits(c, "00000000", &goal) == (EX_L | EX_R) && !goal);
  // cross
  c.reset(); feedAll(c, "11111111", 60); feedAll(c, "00011000", 90);
  CHECK(endExits(c, "00011000", &goal) == (EX_L | EX_S | EX_R) && !goal);
  // straight-on detection uses channels 3-6 (indices 2-5)
  c.reset(); feedAll(c, "00011111", 60); feedAll(c, "00100000", 90);
  CHECK(endExits(c, "00100000", &goal) == (EX_S | EX_R));
  c.reset(); feedAll(c, "00011111", 60); feedAll(c, "01000000", 90);
  CHECK(endExits(c, "01000000", &goal) == EX_R);
  // goal square: all black for the whole inch
  c.reset(); feedAll(c, "11111111", 150);
  CHECK(endExits(c, "11111111", &goal) && goal);
  // goal at exactly 80 % all-black frames
  c.reset(); feedAll(c, "00011000", 30); feedAll(c, "11111111", 120);
  endExits(c, "11111111", &goal); CHECK(goal);
  // 79 %: not a goal
  c.reset(); feedAll(c, "00011000", 32); feedAll(c, "11111111", 118);
  endExits(c, "11111111", &goal); CHECK(!goal);
  // crossing line (19 mm of 45 mm) followed by black at the end (e.g. a second crossing): not a goal
  c.reset(); feedAll(c, "11111111", 63); feedAll(c, "00011000", 80); feedAll(c, "11111111", 7);
  CHECK(endExits(c, "11111111", &goal) == (EX_L | EX_S | EX_R) && !goal);
  // all black during the inch but not at its end: not a goal
  c.reset(); feedAll(c, "11111111", 149);
  CHECK(endExits(c, "00011000", &goal) == (EX_L | EX_S | EX_R) && !goal);
  // dead end frames (all white) give no exits
  c.reset(); feedAll(c, "00000000", 150);
  CHECK(endExits(c, "00000000", &goal) == 0 && !goal);
  // no frames at all: never a goal
  const bool allB[8] = {true, true, true, true, true, true, true, true};
  c.reset(); CHECK(!c.goal(allB));
}

// Robot-level junction handling with static frames (LEARN mode).
static void test_junction_states() {
  Bench b;
  b.cmd("mode learn");
  b.press(100);
  b.run(COUNTDOWN_MS + 10);
  CHECK(b.r.state() == M_FOLLOW);
  // one loop of branch frames is not enough (JUNC_CONFIRM = 2)
  b.frame("11111000"); b.tick();
  CHECK(b.r.state() == M_FOLLOW);
  b.frame("00011000"); b.tick();
  b.frame("11111000"); b.tick(); b.tick();
  CHECK(b.r.state() == INCH);
  CHECK(b.r.inchMs() == 300);  // 45 mm at 150 mm/s
  CHECK(b.out.dutyL > 0 && b.out.dutyL == b.out.dutyR);  // straight, no PID
  CHECK(b.out.dutyL == pctToDuty(30, b.r.dutyMax()));
  b.run(20);                    // still over the crossing line: left flag
  b.frame("00011000");
  b.run(290);
  CHECK(b.r.state() == TURN);  // L + S -> left-hand rule takes L
  CHECK_STR(b.r.learnPath(), "L");
  // turn: spin left; must lose the centre line first, then find it after TURN_MIN_MS
  b.tick();
  CHECK(b.out.dutyL <= 0 && b.out.dutyR > 0);
  b.frame("00000000"); b.run(20);
  b.frame("00011000"); b.tick();
  CHECK(b.r.state() == TURN);  // before TURN_MIN_MS
  b.run(120);
  CHECK(b.r.state() == M_FOLLOW);
  // dead end: no line while centred for DEADEND_CONFIRM loops -> TURN B
  b.frame("00000000"); b.tick(); b.tick();
  CHECK(b.r.state() == M_FOLLOW);
  b.tick();
  CHECK(b.r.state() == TURN);
  CHECK_STR(b.r.learnPath(), "LB");
  // turn timeout -> LOST
  b.run(TURN_MS_MAX + 10);
  CHECK(b.r.state() == LOST);
  CHECK_STR(b.r.reason(), "turn timeout");
  CHECK(b.motorsOff() || b.out.brakeL);

  // a turn that starts on the straight line must leave it first: centre black for 400 ms stays in TURN
  Bench t;
  t.cmd("mode learn");
  t.press(100); t.run(COUNTDOWN_MS + 10);
  t.frame("11111000"); t.run(30);
  t.frame("00011000"); t.run(300);
  CHECK(t.r.state() == TURN);
  t.run(400);
  CHECK(t.r.state() == TURN);
  t.frame("00000000"); t.run(10);
  t.frame("00011000"); t.tick();
  CHECK(t.r.state() == M_FOLLOW);
  // a right turn spins right
  Bench rt;
  rt.cmd("mode learn");
  rt.press(100); rt.run(COUNTDOWN_MS + 10);
  rt.frame("00011111"); rt.run(30);
  rt.frame("00000000"); rt.run(300);
  CHECK(rt.r.state() == TURN);
  rt.tick();
  CHECK(rt.out.dutyL > 0 && rt.out.dutyR < 0);
  CHECK_STR(rt.r.learnPath(), "");  // a corner is not recorded

  // RUN: the stored letter is not among the exits -> LOST path mismatch at once (no turn)
  Bench pm;
  CHECK(pm.r.loadPath("R"));
  pm.cmd("mode run");
  pm.press(100); pm.run(COUNTDOWN_MS + 10);
  pm.frame("11111000"); pm.run(30);       // left branch + straight: no right exit
  pm.frame("00011000"); pm.run(290);
  CHECK(pm.r.state() == LOST);
  CHECK_STR(pm.r.reason(), "path mismatch");
  CHECK(pm.r.logLen() == 1 && pm.r.logAt(0).choice == '?');
  // line lost off-centre in M_FOLLOW -> LOST after LOST_MS (not a dead end)
  Bench c;
  c.cmd("mode learn");
  c.press(100); c.run(COUNTDOWN_MS + 10);
  c.frame("00000001"); c.run(20);  // pos 7000 (far right)
  c.frame("00000000"); c.run(LOST_MS - 10);
  CHECK(c.r.state() == M_FOLLOW);
  c.run(20);
  CHECK(c.r.state() == LOST);
  CHECK_STR(c.r.reason(), "line lost");
}

// The test maze in the 2-D world: LEARN then RUN, and a corrupted path.
static void test_maze_sim() {
  MazeFile m = loadMaze(MAZE_JSON);
  CHECK(m.ok);
  if (!m.ok) return;
  CHECK(m.startHeading == "N");
  World w0 = mazeWorld(m);

  // LEARN
  WorldRun learn(w0);
  learn.b.cmd("mode learn");
  State s = learn.runUntilEnd(120000);
  CHECK(s == GOAL);
  CHECK_STR(learn.b.r.rawRecord(), m.recorded);
  CHECK_STR(learn.b.r.path(), m.shortened);
  CHECK(learn.b.r.takeSave() & SAVE_PATH);
  // node-by-node decisions == explore log without the straight-through nodes (exits "S": no branch, no stop)
  std::string want, got;
  for (size_t i = 0; i < m.logExits.size(); i++) {
    if (m.logExits[i] == "S") continue;
    want += m.logExits[i] + ">" + m.logChoice[i] + (m.logRecorded[i] ? "*" : "") + " ";
  }
  for (uint8_t i = 0; i < learn.b.r.logLen(); i++) {
    const Decision& d = learn.b.r.logAt(i);
    got += exitsStr(d.exits) + ">" + d.choice + (d.recorded ? "*" : "") + " ";
  }
  CHECK_STR(got, want);
  printf("  learn: %u decisions, raw %s -> %s, %u ms\n", learn.b.r.logLen(), learn.b.r.rawRecord(), learn.b.r.path(),
         (unsigned)(learn.b.t - 1000));

  // RUN with the learned path (loaded as after a reboot)
  WorldRun run(w0);
  run.b.cmd("mode run");
  CHECK(run.b.r.loadPath(learn.b.r.path()));
  s = run.runUntilEnd(60000);
  CHECK(s == GOAL);
  // the robot stops with the sensor bar on the goal square, short of the node: count the goal node when the bar
  // centre is inside the square
  double scx = run.w.x + run.w.sensorAhead * cos(run.w.phi), scy = run.w.y + run.w.sensorAhead * sin(run.w.phi);
  double gx = m.goal[0] * m.cell, gy = m.goal[1] * m.cell;
  bool onGoal = fabs(scx - gx) <= m.goalSide / 2 && fabs(scy - gy) <= m.goalSide / 2;
  CHECK(onGoal);
  if (onGoal && run.w.visits.back() != std::make_pair(m.goal[0], m.goal[1]))
    run.w.visits.push_back(std::make_pair(m.goal[0], m.goal[1]));
  std::string nodes, wantNodes;
  for (auto& v : run.w.visits) nodes += std::to_string(v.first) + "," + std::to_string(v.second) + " ";
  for (size_t i = 0; i + 1 < m.replay.size(); i += 2) wantNodes += std::to_string(m.replay[i]) + "," + std::to_string(m.replay[i + 1]) + " ";
  CHECK_STR(nodes, wantNodes);
  printf("  run: nodes %s, %u ms\n", nodes.c_str(), (unsigned)(run.b.t - 1000));

  // corrupted paths -> LOST path mismatch
  const char* bad[] = {"SLL", "SRLL", "RRL", "SR", "L"};
  for (const char* p : bad) {
    WorldRun r(w0);
    r.b.cmd("mode run");
    CHECK(r.b.r.loadPath(p));
    s = r.runUntilEnd(60000);
    CHECK(s == LOST);
    CHECK_STR(r.b.r.reason(), "path mismatch");
  }
}

// FOLLOW on a 2-D course: straight with a 90 degree bend, started 6 mm off the line and 8 degrees skewed.
static void test_line_follow() {
  World w;
  w.addLine(0, 0, 0, 600, 19);
  w.addLine(0, 600, 500, 600, 19);
  w.x = 6; w.y = 0; w.phi = M_PI / 2 + 8 * M_PI / 180;
  WorldRun r(w);
  r.b.cmd("mode line");
  r.b.in.startPressed = true;
  for (int i = 0; i < 40; i++) r.step();
  r.b.in.startPressed = false;
  double maxErr = 0;
  bool sawSearch = false;
  for (uint32_t e = 0; e < 6000; e += LOOP_MS) {
    r.step();
    if (r.b.r.state() == SEARCH) sawSearch = true;
    if (r.w.y > 150 && r.w.y < 500 && r.w.x < 100) maxErr = fmax(maxErr, fabs(r.w.x));
    if (r.w.x > 300) break;
  }
  CHECK(r.b.r.state() == FOLLOW);
  CHECK(r.w.x > 300 && fabs(r.w.y - 600) < 15);  // took the bend
  CHECK(maxErr < 6);                              // settled on the straight
  printf("  follow: max lateral error on the straight %.1f mm, search used at the bend: %s\n", maxErr,
         sawSearch ? "yes" : "no");
  // robot lifted off the course: SEARCH (spin towards the side the line was last seen), LOST after SEARCH_MS
  r.w.tape.clear();
  uint32_t t0 = r.b.t;
  while (r.b.r.state() == FOLLOW && r.b.t - t0 < 1000) r.step();
  CHECK(r.b.r.state() == SEARCH);
  uint32_t lostAt = r.b.t - t0;
  CHECK(lostAt >= LOST_MS && lostAt <= LOST_MS + 6);
  r.step(); r.step();
  CHECK(r.b.out.dutyL != 0 && r.b.out.dutyL == -r.b.out.dutyR);  // spin in place
  uint32_t s0 = r.b.t;
  while (r.b.r.state() == SEARCH && r.b.t - s0 < 4000) r.step();
  CHECK(r.b.r.state() == LOST);
  CHECK(r.b.t - s0 >= SEARCH_MS - 6 && r.b.t - s0 <= SEARCH_MS + 2);
  CHECK_STR(r.b.r.reason(), "line lost");
  // SEARCH finds the line again in the middle four channels -> FOLLOW
  Bench s;
  startRun(s, "line");
  s.frame("00000011"); s.run(20);  // line seen on the right
  s.frame("00000000"); s.run(LOST_MS + 10);
  CHECK(s.r.state() == SEARCH);
  CHECK(s.out.dutyL > 0 && s.out.dutyR < 0);  // spins right, towards the last side
  s.frame("10000000"); s.run(20);
  CHECK(s.r.state() == SEARCH);              // outer channel only: keep searching
  s.frame("00100000"); s.tick();
  CHECK(s.r.state() == FOLLOW);
}

static void test_safe_boot_and_idle() {
  Bench b;
  for (int i = 0; i < 1500; i++) {  // 3 s in IDLE with a line under the bar
    b.tick();
    if (!b.motorsOff() || b.out.ledOn) { CHECK(false); break; }
  }
  CHECK(b.r.state() == IDLE);
  CHECK(b.out.b > 0 && b.out.r == 0);  // LINE mode: blue
  // COUNTDOWN: zero duty until release + COUNTDOWN_MS
  b.in.startPressed = true;
  b.run(100);
  CHECK(b.r.state() == IDLE && b.motorsOff());
  b.in.startPressed = false;
  uint32_t rel = b.t;
  b.tick();
  bool zero = true;
  while (b.r.state() != FOLLOW && b.t - rel < 2000) {
    if (b.r.state() == COUNTDOWN && !b.motorsOff()) zero = false;
    b.tick();
  }
  CHECK(zero);
  CHECK(b.r.state() == FOLLOW);
  uint32_t dt = b.t - rel;  // release debounced at rel + 30, countdown 1000 ms
  CHECK(dt >= COUNTDOWN_MS + DEBOUNCE_MS && dt <= COUNTDOWN_MS + DEBOUNCE_MS + 6);
  CHECK(b.out.stby && b.out.dutyL > 0);
  // RUN without a path refuses
  Bench c;
  c.cmd("mode run");
  CHECK_STR(c.cmd("start"), "ERR path");
  c.press(100);
  CHECK(c.r.state() == IDLE);
  // no calibration refuses
  Bench d(1000, 7400, false);
  CHECK_STR(d.cmd("start"), "ERR cal");
  d.press(100);
  CHECK(d.r.state() == IDLE && d.motorsOff());
}

static void test_cal() {
  Bench b(1000, 7400, false);
  CHECK_STR(b.r.calStatus(), "none");
  b.press(LONG_PRESS_MS + 50);  // long press -> CAL on release
  CHECK(b.r.state() == CAL);
  // only spins: equal and opposite duty
  bool spinOnly = true;
  int sweepsLeft = 0, sweepsRight = 0, lastDir = 0;
  for (int k = 0; b.r.state() == CAL && k < 2000; k++) {
    b.frame((k / 20) % 2 ? "11110000" : "00001111");
    b.tick();
    if (b.out.dutyL != -b.out.dutyR && b.out.dutyL != 0 && b.out.dutyR != 0) spinOnly = false;
    int dir = b.out.dutyR > 0 ? 1 : (b.out.dutyR < 0 ? -1 : 0);
    if (dir != 0 && dir != lastDir) { if (dir > 0) sweepsLeft++; else sweepsRight++; lastDir = dir; }
    if (b.r.state() == CAL) CHECK(b.out.ledOn);
  }
  CHECK(spinOnly);
  CHECK(sweepsLeft == 2 && sweepsRight == 1);  // left, right (twice in a row), left
  CHECK(b.r.state() == IDLE);
  CHECK(b.r.calibration().valid);
  CHECK(b.events.find("cal min=300,300,300,300,300,300,300,300 max=2800,") == 0);
  CHECK(b.r.takeSave() & SAVE_CAL);
  CHECK_STR(b.r.calStatus(), "ok");
  // a channel that never sees black -> ERR cal, old calibration kept
  b.events.clear();
  CHECK_STR(b.cmd("cal"), "OK");
  for (int k = 0; b.r.state() == CAL && k < 2000; k++) {
    b.frame((k / 20) % 2 ? "11110000" : "00001110");
    b.tick();
  }
  CHECK_STR(b.events, "ERR cal\n");
  CHECK(b.r.calibration().mx[7] == 2800);
  CHECK_STR(b.r.calStatus(), "failed");
  CHECK(b.r.calibration().valid);
  CHECK((b.r.takeSave() & SAVE_CAL) == 0);
  // stop during CAL
  b.cmd("cal"); b.run(100);
  b.cmd("stop"); b.tick();
  CHECK(b.r.state() == STOPPED);
}

static void startRun(Bench& b, const char* mode) {
  std::string m = std::string("mode ") + mode;
  b.cmd(m.c_str());
  b.frame("00011000");
  b.cmd("start");
  b.run(COUNTDOWN_MS + 4);
}

static void test_stop_everywhere() {
  // a stop request acts in every running state and in COUNTDOWN and CAL
  const State targets[] = {COUNTDOWN, CAL, FOLLOW, SEARCH, M_FOLLOW, INCH, TURN};
  for (State tgt : targets) {
    for (int how = 0; how < 3; how++) {  // button, console, web
      Bench b;
      if (tgt == CAL) b.cmd("cal");
      else if (tgt == COUNTDOWN) { b.cmd("start"); b.run(100); }
      else if (tgt == FOLLOW || tgt == SEARCH) {
        startRun(b, "line");
        if (tgt == SEARCH) { b.frame("00000000"); b.run(LOST_MS + 10); }
      } else {
        startRun(b, "learn");
        if (tgt == INCH || tgt == TURN) { b.frame("11111000"); b.run(4); }
        if (tgt == TURN) { b.frame("00000000"); b.run(310); }
      }
      CHECK(b.r.state() == tgt);
      if (how == 0) {
        b.in.startPressed = true;
        b.run(PRESS_MIN_MS + 2);  // acts at press recognition (held >= 50 ms), not on release
        CHECK(b.r.state() == STOPPED);
        CHECK_STR(b.r.reason(), "button");
        b.in.startPressed = false;
        b.run(100);
        CHECK(b.r.state() == STOPPED);  // the press is used up: its release does nothing
      } else {
        CHECK_STR(b.cmd("stop", how == 1 ? SRC_CONSOLE : SRC_WEB), "OK");
        b.tick();
        CHECK(b.r.state() == STOPPED);
        CHECK_STR(b.r.reason(), "stop");
      }
      // brake BRAKE_MS then coast with STBY LOW
      CHECK(b.out.dutyL == 0 && b.out.dutyR == 0);
      b.run(BRAKE_MS + 4);
      CHECK(b.motorsOff() && !b.out.brakeL);
      // short press -> IDLE, and that press does not start a run
      b.press(100);
      CHECK(b.r.state() == IDLE);
      b.run(COUNTDOWN_MS + 100);
      CHECK(b.r.state() == IDLE && b.motorsOff());
    }
  }
  // a 45 ms tap while running is not a stop
  Bench c;
  startRun(c, "line");
  c.in.startPressed = true; c.run(44); c.in.startPressed = false; c.run(100);
  CHECK(c.r.state() == FOLLOW);
  // brake: IN1 = IN2 = HIGH needs STBY HIGH
  c.cmd("stop"); c.tick();
  CHECK(c.out.brakeL && c.out.brakeR && c.out.stby);
}

static void test_run_limits() {
  Bench b;
  startRun(b, "line");
  CHECK(b.r.state() == FOLLOW);
  b.run(RUN_MAX_MS - 20);
  CHECK(b.r.state() == FOLLOW);
  b.run(30);
  CHECK(b.r.state() == STOPPED);
  CHECK_STR(b.r.reason(), "timeout");
  // path full: a LEARN run with MAZE_PATH_MAX + 1 recorded letters that never shorten (alternating L S choices)
  Bench c;
  startRun(c, "learn");
  int junc = 0;
  while (c.r.state() != STOPPED && junc < 100) {
    c.frame("11111000"); c.run(20);          // left + straight branch
    c.frame("00011000"); c.run(310);         // inch, straight ahead -> L (recorded)
    c.frame("00000000"); c.run(20);
    c.frame("00011000"); c.run(130);         // turn done
    junc++;
  }
  CHECK(c.r.state() == STOPPED);
  CHECK_STR(c.r.reason(), "path full");
  CHECK(junc == MAZE_PATH_MAX + 1);
  // junction limit: corners are not recorded but count as junctions
  Bench d;
  startRun(d, "learn");
  junc = 0;
  while (d.r.state() != STOPPED && junc < 300) {
    d.frame("11111000"); d.run(20);
    d.frame("00000000"); d.run(310);         // left corner only (forced, not recorded)
    d.frame("00011000"); d.run(130);
    junc++;
  }
  CHECK(d.r.state() == STOPPED);
  CHECK_STR(d.r.reason(), "junctions");
  CHECK(junc == JUNCTION_MAX + 1);
  CHECK(d.r.learnPath()[0] == 0);
}

static void test_drive_bench() {
  Bench b;
  CHECK_STR(b.cmd("drive 30 30 1000"), "OK");
  b.tick();
  uint32_t t0 = b.t;
  CHECK(b.out.dutyL == pctToDuty(30, b.r.dutyMax()) && b.out.stby);
  while (b.out.dutyL != 0 && b.t - t0 < 3000) b.tick();
  CHECK(b.t - t0 >= 998 && b.t - t0 <= 1002);
  CHECK(b.out.brakeL);
  b.run(BRAKE_MS + 4);
  CHECK(b.motorsOff());
  CHECK_STR(b.cmd("drive 30 30 1001"), "ERR range");
  CHECK_STR(b.cmd("drive 101 0 10"), "ERR range");
  CHECK_STR(b.cmd("drive -101 0 10"), "ERR range");
  CHECK_STR(b.cmd("drive 0 0 0"), "ERR range");
  CHECK_STR(b.cmd("drive 0 0 -5"), "ERR range");
  CHECK_STR(b.cmd("drive -100 100 1"), "OK");
  CHECK_STR(b.cmd("drive 10 10"), "ERR ?");
  CHECK_STR(b.cmd("drive 10 10 10 10"), "ERR ?");
  CHECK_STR(b.cmd("drive a 10 10"), "ERR ?");
  CHECK_STR(b.cmd("drive 99999999999 0 10"), "ERR range");
  // stop ends a bench drive at once; START press too
  b.cmd("drive 50 50 1000"); b.run(20);
  CHECK(b.out.dutyL > 0);
  b.cmd("stop"); b.tick();
  CHECK(b.out.dutyL == 0);
  b.cmd("drive 50 50 1000"); b.run(20);
  b.in.startPressed = true; b.run(60); b.in.startPressed = false; b.run(60);
  CHECK(b.out.dutyL == 0 && b.r.state() == IDLE);
  // the web page may drive too (same IDLE-only and 1000 ms rules), but may not set the Wi-Fi password
  CHECK_STR(b.cmd("drive 10 10 10", SRC_WEB), "OK");
  CHECK_STR(b.cmd("drive 10 10 1001", SRC_WEB), "ERR range");
  b.run(20);
  // sign change goes through 0 for one loop
  b.run(100);
  b.cmd("drive 40 -40 500"); b.run(20);
  CHECK(b.out.dutyL > 0 && b.out.dutyR < 0);
  b.cmd("drive -40 40 500"); b.tick();
  CHECK(b.out.dutyL == 0 && b.out.dutyR == 0);
  b.tick();
  CHECK(b.out.dutyL < 0 && b.out.dutyR > 0);
  // motor invert
  b.r.setInvert(true, false);
  b.tick();
  CHECK(b.out.dutyL == 0);  // flipped sign also passes through 0
  b.tick();
  CHECK(b.out.dutyL > 0 && b.out.dutyR > 0);
}

static void test_battery() {
  // duty cap at 6.4 / 7.4 / 8.4 V (pack voltage after the filter has settled)
  const uint32_t mv[] = {6400, 7400, 8400};
  const uint16_t cap[] = {958, 829, 730};  // 6.4 V reads 6402 mV after the 1489 mV pin quantisation
  for (int i = 0; i < 3; i++) {
    Bench b(1000, 7400);
    b.in.vbatPinMv = pinMvFor(mv[i]);
    b.run(8000);
    CHECK(b.r.state() == IDLE);
    CHECK(b.r.dutyMax() == cap[i]);
    CHECK(b.r.dutyMax() == dutyMaxForMv(pinToVbatMv(pinMvFor(mv[i]))));
    b.cmd("drive 100 -100 100"); b.tick(); b.tick();
    CHECK(b.out.dutyL == cap[i] && b.out.dutyR == -(int)cap[i]);
  }
  // boot below 6.6 V -> LOW_BATT; above it -> IDLE
  Bench low(1000, 6550); low.tick();
  CHECK(low.r.state() == LOW_BATT);
  CHECK(low.out.r == 255 || low.out.r == 0);
  Bench ok(1000, 6650); ok.tick();
  CHECK(ok.r.state() == IDLE);
  // USB only (no pack, VBAT reads ~0): not LOW_BATT, but running and drive are refused
  Bench usb(1000, 0); usb.tick();
  CHECK(usb.r.state() == IDLE && usb.r.dutyMax() == 0);
  CHECK_STR(usb.cmd("start"), "ERR vbat");
  CHECK_STR(usb.cmd("cal"), "ERR vbat");
  CHECK_STR(usb.cmd("drive 10 10 100"), "ERR vbat");
  usb.run(3000);
  CHECK(usb.r.state() == IDLE);  // USB only stays usable for the console, never LOW_BATT
  Bench usb2(1000, 3900); usb2.tick();
  CHECK(usb2.r.dutyMax() == 0 && usb2.r.state() == IDLE);
  // running: below 6.4 V needs 2 s (filtered), a short dip does not count
  Bench b;
  startRun(b, "line");
  b.in.vbatPinMv = pinMvFor(6000);
  b.run(1500);
  b.in.vbatPinMv = pinMvFor(7400);
  b.run(1500);
  CHECK(b.r.state() == FOLLOW);
  b.in.vbatPinMv = pinMvFor(6000);
  uint32_t t0 = b.t;
  while (b.r.state() == FOLLOW && b.t - t0 < 5000) b.tick();
  CHECK(b.r.state() == LOW_BATT);
  CHECK_STR(b.r.reason(), "low battery");
  uint32_t took = b.t - t0;
  CHECK(took >= VBAT_LOW_HOLD_MS && took <= VBAT_LOW_HOLD_MS + 1000);
  b.run(BRAKE_MS + 4);
  CHECK(b.motorsOff());
  b.press(100); b.press(3000);
  CHECK(b.r.state() == LOW_BATT);  // stays until reset
  CHECK_STR(b.cmd("start"), "ERR busy");
  // low battery in IDLE too
  Bench i(1000, 7400);
  i.in.vbatPinMv = pinMvFor(6300);
  i.run(4000);
  CHECK(i.r.state() == LOW_BATT);
  // pack switched off while running -> STOPPED "vbat"
  Bench o;
  startRun(o, "line");
  o.in.vbatPinMv = 0;
  o.run(1500);
  CHECK(o.r.state() == STOPPED);
  CHECK_STR(o.r.reason(), "vbat");
  CHECK(o.motorsOff());
}

static void test_console() {
  Bench b;
  CHECK(b.console("help").find("help status sensors") == 0);
  b.tick();
  CHECK_STR(b.console("status"), "state=IDLE mode=line vbat=7.40 duty_max=829 path= reason=-");
  CHECK_STR(b.console("get"),
            "kp=0.012 ki=0 kd=0.15 i_max=2000 line_pct=45 maze_pct=30 inch_pct=30 turn_pct=40 inch_speed_mm_s=150");
  CHECK_STR(b.console("set kp 0.02"), "OK");
  CHECK_STR(b.console("set kp 1.5"), "ERR range");
  CHECK_STR(b.console("set kp -0.1"), "ERR range");
  CHECK_STR(b.console("set kp abc"), "ERR ?");
  CHECK_STR(b.console("set kp 0.0.1"), "ERR ?");
  CHECK_STR(b.console("set kp"), "ERR ?");
  CHECK_STR(b.console("set nope 1"), "ERR ?");
  CHECK_STR(b.console("set line_pct 45.5"), "ERR range");
  CHECK_STR(b.console("set line_pct 101"), "ERR range");
  CHECK_STR(b.console("set inch_pct 5"), "ERR range");
  CHECK_STR(b.console("set inch_speed_mm_s 180"), "OK");
  CHECK_STR(b.console("set ki .001"), "OK");
  CHECK_STR(b.console("set ki -"), "ERR ?");
  CHECK(b.console("get").find("kp=0.02 ki=0.001 ") == 0);
  CHECK(b.r.tuning().v[P_INCH_SPEED] == 180);
  CHECK((b.r.takeSave() & SAVE_TUNING) == 0);  // set alone never writes NVS
  CHECK_STR(b.console("save"), "OK");
  CHECK(b.r.takeSave() == (SAVE_TUNING | SAVE_MODE));
  CHECK_STR(b.console("mode learn"), "OK");
  CHECK(b.r.mode() == MODE_LEARN);
  CHECK_STR(b.console("mode fast"), "ERR ?");
  CHECK_STR(b.console("mode"), "ERR ?");
  CHECK_STR(b.console("path"), "path=");
  CHECK_STR(b.console("path clear"), "OK");
  CHECK_STR(b.console("path wipe"), "ERR ?");
  CHECK_STR(b.console("bogus"), "ERR ?");
  CHECK_STR(b.console("status now"), "ERR ?");
  CHECK_STR(b.console("STATUS"), "ERR ?");
  // over-long line (> CONSOLE_LINE_MAX characters) -> ERR ?, and the next line works again
  std::string longLine(CONSOLE_LINE_MAX + 1, 'x');
  CHECK_STR(b.console(longLine.c_str()), "ERR ?");
  std::string longStatus = "status" + std::string(CONSOLE_LINE_MAX, ' ');
  CHECK_STR(b.console(longStatus.c_str()), "ERR ?");
  float kpBefore = b.r.tuning().v[P_KP];
  std::string longSet = "set kp 0." + std::string(CONSOLE_LINE_MAX, '0') + "1";  // valid if it were cut short
  CHECK_STR(b.console(longSet.c_str()), "ERR ?");
  CHECK(b.r.tuning().v[P_KP] == kpBefore);
  CHECK(b.console("status").find("state=IDLE") == 0);
  // empty line: no reply
  CHECK_STR(b.console(""), "");
  // sensors: reply follows as an event after the IR LEDs settle
  b.frame("00011000");
  CHECK_STR(b.console("sensors"), "");
  b.tick();
  CHECK(b.out.ledOn);
  b.run(10);
  CHECK_STR(b.events, "raw=300,300,300,2800,2800,300,300,300 norm=0,0,0,1000,1000,0,0,0 pos=3500\n");
  b.events.clear();
  b.frame("00000000");
  b.console("sensors"); b.run(10);
  CHECK(b.events.find("pos=-1") != std::string::npos);
  b.run(SENSE_HOLD_MS + 10);
  CHECK(!b.out.ledOn);
  // busy states: only help/status/sensors/get/path/stop
  b.console("mode line");
  startRun(b, "line");
  CHECK(b.r.state() == FOLLOW);
  const char* busy[] = {"start", "cal", "mode run", "set kp 0.1", "save", "path clear", "drive 1 1 1", "wifi abcdefgh"};
  for (const char* c : busy) CHECK_STR(b.console(c), "ERR busy");
  CHECK(b.console("status").find("state=FOLLOW") == 0);
  CHECK(b.console("get").find("kp=") == 0);
  CHECK_STR(b.console("path"), "path=");
  CHECK(b.console("help").size() > 10);
  CHECK_STR(b.console("stop"), "OK");
  b.tick();
  CHECK(b.r.state() == STOPPED);
  // STOPPED: stop returns to IDLE (web page has no button)
  CHECK_STR(b.console("start"), "ERR busy");
  CHECK_STR(b.console("stop"), "OK");
  CHECK(b.r.state() == IDLE);
  // web command rules
  CHECK_STR(b.cmd("help", SRC_WEB), "ERR ?");
  CHECK_STR(b.cmd("sensors", SRC_WEB), "ERR ?");
  CHECK_STR(b.cmd("wifi abcdefgh", SRC_WEB), "ERR ?");
  CHECK_STR(b.cmd("mode learn", SRC_WEB), "OK");
  CHECK_STR(b.cmd("set kd 0.2", SRC_WEB), "OK");
  CHECK_STR(b.cmd("save", SRC_WEB), "OK");
  CHECK_STR(b.cmd("path clear", SRC_WEB), "OK");
  CHECK_STR(b.cmd("cal", SRC_WEB), "OK");
  CHECK(b.r.state() == CAL);
  CHECK_STR(b.cmd("set kd 0.3", SRC_WEB), "ERR busy");
  CHECK_STR(b.cmd("stop", SRC_WEB), "OK");
}

static void test_wifi_password() {
  Bench b;
  b.r.takeSave();
  CHECK_STR(b.console("wifi short12"), "ERR len");  // 7 characters
  CHECK_STR(b.console("wifi"), "ERR len");
  std::string p63(63, 'a'), p64(64, 'a');
  CHECK_STR(b.console(("wifi " + p64).c_str()), "ERR len");
  CHECK_STR(b.console(("wifi " + p63).c_str()), "OK");
  CHECK_STR(b.r.wifiPassword(), p63);
  CHECK(b.r.takeSave() == SAVE_WIFI);
  const char* secret = "Maze pass 2026!";
  std::string rep = b.console((std::string("wifi ") + secret).c_str());
  CHECK_STR(rep, "OK");
  CHECK_STR(b.r.wifiPassword(), secret);
  // the password is never printed: not in any reply or event
  std::string all;
  const char* cmds[] = {"status", "get", "help", "path", "sensors"};
  for (const char* c : cmds) all += b.console(c);
  b.run(20);
  all += b.events;
  CHECK(all.find("Maze pass") == std::string::npos);
  CHECK(all.find("aaaaaaaa") == std::string::npos);
  CHECK_STR(b.console("wifi bad\tpassword"), "ERR len");  // control character
  CHECK_STR(b.console("wifi off"), "OK");
  CHECK_STR(b.r.wifiPassword(), "");
  CHECK(!Robot::validPassword(""));
  CHECK(!b.r.loadWifi("1234567"));
  CHECK(b.r.loadWifi("12345678"));
}

static void test_mode_button_and_rgb() {
  Bench b;
  CHECK(b.r.mode() == MODE_LINE);
  b.in.modePressed = true; b.run(80); b.in.modePressed = false; b.run(60);
  CHECK(b.r.mode() == MODE_LEARN);
  CHECK(b.out.r > 0 && b.out.g > 0 && b.out.b == 0);  // yellow
  b.in.modePressed = true; b.run(80); b.in.modePressed = false; b.run(60);
  CHECK(b.r.mode() == MODE_RUN);
  // RUN without a path: green blinking 2 Hz
  int on = 0, off = 0;
  for (int i = 0; i < 500; i++) { b.tick(); if (b.out.g) on++; else off++; }
  CHECK(on > 200 && off > 200);
  b.in.modePressed = true; b.run(80); b.in.modePressed = false; b.run(60);
  CHECK(b.r.mode() == MODE_LINE);
  // breathing never fully off in IDLE
  bool allOn = true;
  for (int i = 0; i < 500; i++) { b.tick(); if (b.out.b == 0) allOn = false; }
  CHECK(allOn);
  // mode button ignored while running
  startRun(b, "learn");
  b.in.modePressed = true; b.run(80); b.in.modePressed = false; b.run(60);
  CHECK(b.r.mode() == MODE_LEARN);
  // loaders reject bad data
  CHECK(!b.r.loadPath("LXS"));
  CHECK(!b.r.loadPath("LBS"));  // B never in a stored path
  CHECK(!b.r.loadMode(3));
  Tuning t; t.defaults(); t.v[P_KP] = 7;
  CHECK(!b.r.loadTuning(t));
  Calibration c = goodCal(); c.mx[3] = 400;
  CHECK(!b.r.loadCalibration(c));
}

// millis() wrap: start at 0xFFFFF000 and run countdown, run limit, low-battery hold and the inch across the wrap.
static void test_millis_wrap() {
  Bench b(0xFFFFF000u);
  b.cmd("mode learn");
  b.cmd("start");
  uint32_t t0 = b.t;
  while (b.r.state() == COUNTDOWN && b.t - t0 < 3000) b.tick();
  CHECK(b.r.state() == M_FOLLOW);
  CHECK(b.t - t0 >= COUNTDOWN_MS && b.t - t0 <= COUNTDOWN_MS + 4);
  // the inch straddles the wrap
  while (b.t < 0xFFFFFF00u && b.t > 0x80000000u) b.tick();
  b.frame("11111000");
  while (b.r.state() != INCH && b.t - t0 < 10000) b.tick();
  CHECK(b.r.state() == INCH);
  uint32_t i0 = b.t - LOOP_MS;  // tick that entered INCH
  b.run(20);
  b.frame("00011000");
  while (b.r.state() == INCH && b.t - i0 < 2000) b.tick();
  CHECK(b.t < 0x1000u);  // wrapped
  CHECK(b.t - i0 >= 300 && b.t - i0 <= 304);
  CHECK(b.r.state() == TURN);
  // turn limit across the wrap window too
  b.frame("00000000");
  uint32_t u0 = b.t;
  while (b.r.state() == TURN && b.t - u0 < 5000) b.tick();
  CHECK(b.t - u0 >= TURN_MS_MAX - 4 && b.t - u0 <= TURN_MS_MAX + 4);
  // run limit counted from a start just before the wrap
  Bench r(0xFFFFFF00u);
  startRun(r, "line");
  r.run(RUN_MAX_MS - 20);
  CHECK(r.r.state() == FOLLOW);
  r.run(30);
  CHECK_STR(r.r.reason(), "timeout");
  // low battery hold across the wrap: the filter needs about 1.4 s to fall below 6.4 V, then 2 s hold
  Bench l(0xFFFFF800u);
  l.in.vbatPinMv = pinMvFor(6200);
  uint32_t l0 = l.t;
  while (l.r.state() == IDLE && l.t - l0 < 8000) l.tick();
  CHECK(l.r.state() == LOW_BATT);
  CHECK(l.t < 0x10000u);  // happened after the wrap
  CHECK(l.t - l0 >= VBAT_LOW_HOLD_MS + 1000 && l.t - l0 <= VBAT_LOW_HOLD_MS + 2000);
}

int main() {
  test_helpers();
  test_shortening();
  test_classifier();
  test_junction_states();
  test_maze_sim();
  test_line_follow();
  test_safe_boot_and_idle();
  test_cal();
  test_stop_everywhere();
  test_run_limits();
  test_drive_bench();
  test_battery();
  test_console();
  test_wifi_password();
  test_mode_button_and_rgb();
  test_millis_wrap();
  printf("%d checks, %d failed\n", g_checks, g_fails);
  return g_fails ? 1 : 0;
}
