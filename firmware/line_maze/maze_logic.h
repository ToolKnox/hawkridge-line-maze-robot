// Line Maze Robot firmware - hardware-free control logic (docs/firmware-spec.md sections 2-9).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// Everything that decides what the robot does lives here: sensor normalisation and line position, PID and motor
// mixing, duty cap, battery filter, button debounce, junction classifier, left-hand rule, path shortening, the state
// machine Robot::tick(now_ms, inputs) -> outputs and the console/web command parser. The .ino only maps pins, ADC,
// LEDC, Wi-Fi and NVS. host-tests/ compiles this header natively.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "config.h"

namespace lm {

enum State : uint8_t { IDLE, CAL, COUNTDOWN, FOLLOW, SEARCH, M_FOLLOW, INCH, TURN, GOAL, STOPPED, LOST, LOW_BATT };
enum Mode : uint8_t { MODE_LINE, MODE_LEARN, MODE_RUN };
enum Source : uint8_t { SRC_CONSOLE, SRC_WEB };
enum SaveBits : uint8_t { SAVE_CAL = 1, SAVE_TUNING = 2, SAVE_MODE = 4, SAVE_PATH = 8, SAVE_WIFI = 16 };
enum ExitBits : uint8_t { EX_L = 1, EX_S = 2, EX_R = 4 };

inline const char* stateName(State s) {
  static const char* const n[] = {"IDLE", "CAL", "COUNTDOWN", "FOLLOW", "SEARCH", "M_FOLLOW", "INCH", "TURN",
                                  "GOAL", "STOPPED", "LOST", "LOW_BATT"};
  return s <= LOW_BATT ? n[s] : "?";
}
inline const char* modeName(Mode m) { return m == MODE_LINE ? "line" : (m == MODE_LEARN ? "learn" : "run"); }

// Wrap-safe interval test for 32-bit millis() values.
inline bool elapsed(uint32_t now, uint32_t start, uint32_t interval) { return (uint32_t)(now - start) >= interval; }

// ADC pin millivolts -> pack millivolts (33 k / 10 k divider).
inline uint32_t pinToVbatMv(uint32_t pinMv) { return pinMv * VBAT_DIV_NUM / VBAT_DIV_DEN; }

// duty_max = min(1023, floor(1023 x V_MOTOR_MAX / VBAT)); below VBAT_FAULT_MV -> 0 (running refused).
inline uint16_t dutyMaxForMv(uint32_t mv) {
  if (mv < VBAT_FAULT_MV) return 0;
  uint32_t d = (uint32_t)DUTY_FULL * V_MOTOR_MAX_MV / mv;
  return d > DUTY_FULL ? DUTY_FULL : (uint16_t)d;
}

// Signed percent of duty_max -> signed duty, |pct| clamped to 100, duty = round(|pct| x duty_max / 100).
inline int16_t pctToDuty(float pct, uint16_t dutyMax) {
  if (pct > 100.0f) pct = 100.0f;
  if (pct < -100.0f) pct = -100.0f;
  int16_t mag = (int16_t)(fabsf(pct) * dutyMax / 100.0f + 0.5f);
  return pct < 0 ? (int16_t)-mag : mag;
}

// n = clamp((raw - min) x 1000 / (max - min), 0, 1000); 0 = white, 1000 = black.
inline int16_t normalise(uint16_t raw, uint16_t mn, uint16_t mx) {
  if (mx <= mn) return 0;
  int32_t v = ((int32_t)raw - (int32_t)mn) * 1000 / ((int32_t)mx - (int32_t)mn);
  return (int16_t)(v < 0 ? 0 : (v > 1000 ? 1000 : v));
}

// Weighted line position 0..7000 (centre 3500) over channels >= NOISE_TH; false = no line (pos unchanged).
inline bool linePosition(const int16_t n[8], int32_t& pos) {
  int32_t num = 0, den = 0;
  for (int i = 0; i < 8; i++) {
    if (n[i] >= NOISE_TH) { num += (int32_t)n[i] * i * 1000; den += n[i]; }
  }
  if (den == 0) return false;
  pos = num / den;
  return true;
}

// ---- maze letters ----
inline int angleOf(char c) {
  switch (c) { case 'S': return 0; case 'R': return 90; case 'B': return 180; case 'L': return 270; default: return -1; }
}
inline char turnFor(int a) {
  switch (((a % 360) + 360) % 360) { case 0: return 'S'; case 90: return 'R'; case 180: return 'B'; default: return 'L'; }
}
inline uint8_t exitBit(char c) { return c == 'L' ? EX_L : (c == 'S' ? EX_S : (c == 'R' ? EX_R : 0)); }

// While the path ends in x B y, replace the three letters by turnFor(angle(x) + 180 + angle(y)).
inline void shortenTail(char* p, uint8_t& len) {
  while (len >= 3 && p[len - 2] == 'B') {
    p[len - 3] = turnFor(angleOf(p[len - 3]) + 180 + angleOf(p[len - 1]));
    len = (uint8_t)(len - 2);
  }
  p[len] = 0;
}

// Left-hand rule: L before S before R; no exit = dead end (B).
inline char leftHand(uint8_t exits) {
  if (exits & EX_L) return 'L';
  if (exits & EX_S) return 'S';
  if (exits & EX_R) return 'R';
  return 'B';
}
inline uint8_t exitCount(uint8_t e) { return (uint8_t)(((e & EX_L) ? 1 : 0) + ((e & EX_S) ? 1 : 0) + ((e & EX_R) ? 1 : 0)); }

// Junction classifier for the inch (spec section 6 steps 2-3).
class JunctionClassifier {
 public:
  void reset() { left_ = right_ = false; loops_ = 0; allBlack_ = 0; }
  void frame(const bool b[8]) {
    loops_++;
    if (b[0]) left_ = true;
    if (b[7]) right_ = true;
    if (all(b)) allBlack_++;
  }
  // Goal: all eight black at the end of the inch and for >= GOAL_FRACTION_PCT % of the inch loops.
  bool goal(const bool b[8]) const {
    return loops_ > 0 && all(b) && (uint32_t)allBlack_ * 100u >= (uint32_t)GOAL_FRACTION_PCT * loops_;
  }
  uint8_t exits(const bool b[8]) const {
    uint8_t e = 0;
    if (left_) e |= EX_L;
    if (b[2] || b[3] || b[4] || b[5]) e |= EX_S;
    if (right_) e |= EX_R;
    return e;
  }
  uint16_t loops() const { return loops_; }
  uint16_t allBlack() const { return allBlack_; }

 private:
  static bool all(const bool b[8]) {
    for (int i = 0; i < 8; i++) if (!b[i]) return false;
    return true;
  }
  bool left_ = false, right_ = false;
  uint16_t loops_ = 0, allBlack_ = 0;
};

// Button: 30 ms debounce; HELD once low for >= 50 ms (raw level still low); release gives SHORT or LONG (>= 2 s).
class Button {
 public:
  enum Event : uint8_t { NONE, HELD, SHORT, LONG };
  void reset(uint32_t now) {
    raw_ = false; stable_ = false; rawSince_ = now; pressSince_ = now; held_ = false; consumed_ = false;
  }
  bool pressed() const { return stable_; }
  void consume() { consumed_ = true; }  // the current press gives no release event
  Event update(uint32_t now, bool rawPressed) {
    if (rawPressed != raw_) { raw_ = rawPressed; rawSince_ = now; }
    if (raw_ != stable_ && elapsed(now, rawSince_, DEBOUNCE_MS)) {
      stable_ = raw_;
      if (stable_) {
        pressSince_ = rawSince_; held_ = false; consumed_ = false;
      } else {
        uint32_t heldMs = rawSince_ - pressSince_;
        bool counted = !consumed_ && heldMs >= PRESS_MIN_MS;
        held_ = false;
        if (counted) return heldMs >= LONG_PRESS_MS ? LONG : SHORT;
        return NONE;
      }
    }
    if (stable_ && raw_ && !held_ && elapsed(now, pressSince_, PRESS_MIN_MS)) { held_ = true; return HELD; }
    return NONE;
  }

 private:
  bool raw_ = false, stable_ = false, held_ = false, consumed_ = false;
  uint32_t rawSince_ = 0, pressSince_ = 0;
};

// ---- tuning values (spec section 9, starred) ----
enum Param : uint8_t { P_KP, P_KI, P_KD, P_I_MAX, P_LINE_PCT, P_MAZE_PCT, P_INCH_PCT, P_TURN_PCT, P_INCH_SPEED, P_COUNT };
struct ParamInfo { const char* name; float lo, hi, def; bool integer; };
static const ParamInfo PARAMS[P_COUNT] = {
    {"kp", 0.0f, 1.0f, DEF_KP, false},
    {"ki", 0.0f, 0.1f, DEF_KI, false},
    {"kd", 0.0f, 5.0f, DEF_KD, false},
    {"i_max", 0.0f, 100000.0f, DEF_I_MAX, true},
    {"line_pct", 0.0f, 100.0f, (float)DEF_LINE_PCT, true},
    {"maze_pct", 0.0f, 100.0f, (float)DEF_MAZE_PCT, true},
    {"inch_pct", 10.0f, 100.0f, (float)DEF_INCH_PCT, true},
    {"turn_pct", 10.0f, 100.0f, (float)DEF_TURN_PCT, true},
    {"inch_speed_mm_s", 20.0f, 2000.0f, (float)DEF_INCH_SPEED, true},
};
struct Tuning {
  float v[P_COUNT];
  void defaults() { for (int i = 0; i < P_COUNT; i++) v[i] = PARAMS[i].def; }
  static bool valid(int i, float x) {
    if (!(x >= PARAMS[i].lo && x <= PARAMS[i].hi)) return false;  // also rejects NaN
    if (PARAMS[i].integer && x != floorf(x)) return false;
    return true;
  }
};

struct Calibration {
  uint16_t mn[8], mx[8];
  bool valid;
  void clear() { for (int i = 0; i < 8; i++) { mn[i] = 0; mx[i] = 0; } valid = false; }
  bool spanOk() const {
    for (int i = 0; i < 8; i++) if ((int32_t)mx[i] - (int32_t)mn[i] < CAL_MIN_SPAN_MV) return false;
    return true;
  }
};

struct Pid {
  float integ = 0, prevErr = 0;
  bool first = true;
  void reset() { integ = 0; prevErr = 0; first = true; }
  // corr (% of duty_max) = KP x err + KI x integ + KD x (err - err_prev); no derivative kick on the first loop.
  float step(float err, const Tuning& t) {
    integ += err * (float)LOOP_MS / 1000.0f;
    float im = t.v[P_I_MAX];
    if (integ > im) integ = im;
    if (integ < -im) integ = -im;
    float d = first ? 0.0f : err - prevErr;
    first = false;
    prevErr = err;
    return t.v[P_KP] * err + t.v[P_KI] * integ + t.v[P_KD] * d;
  }
};

struct Inputs {
  uint16_t raw[8];      // bar outputs in mV (analogReadMilliVolts), channel 1..8 as wired
  uint16_t vbatPinMv;   // divider mid-point in mV
  bool startPressed;    // raw level, true = pressed (pin low)
  bool modePressed;
};

struct Outputs {
  int16_t dutyL, dutyR;  // -1023..1023, sign = direction after invert
  bool brakeL, brakeR;   // IN1 = IN2 = HIGH, PWM full
  bool stby;             // driver enable
  bool ledOn;            // sensor bar IR LEDs
  uint8_t r, g, b;       // status colour (full scale; the .ino dims it)
};

struct Decision { uint8_t exits; char choice; bool recorded; };

class Robot {
 public:
  static const uint8_t LOG_MAX = 128;

  void begin(uint32_t now) {
    state_ = IDLE; mode_ = MODE_LINE; now_ = now; stateT_ = now; reason_ = "-";
    btnStart_.reset(now); btnMode_.reset(now);
    tune_.defaults(); cal_.clear(); calResult_ = 0;
    vInit_ = false; bootLow_ = false; lowActive_ = false; filt8_ = 0; vbatMv_ = 0; dutyMax_ = 0; lastV_ = now;
    memset(raw_, 0, sizeof(raw_)); memset(n_, 0, sizeof(n_)); memset(b_, 0, sizeof(b_));
    pos_ = 3500; lineSeen_ = false;
    path_[0] = 0; pathLen_ = 0; learn_[0] = 0; learnLen_ = 0; rawRec_[0] = 0; rawLen_ = 0; logLen_ = 0;
    bench_ = false; benchFresh_ = false; braking_ = false; driving_ = false; prevL_ = prevR_ = 0;
    invL_ = MOTOR_L_INVERT; invR_ = MOTOR_R_INVERT; barRev_ = BAR_REVERSED;
    senseOn_ = false; sensePending_ = false; refuseT_ = now - 10000; refused_ = false;
    stopReq_ = false; wifi_[0] = 0; saveBits_ = 0; lineLen_ = 0; over_ = false;
    reply_[0] = 0; event_[0] = 0;
    memset(&out_, 0, sizeof(out_));
  }

  const Outputs& tick(uint32_t now, const Inputs& in) {
    now_ = now;
    for (int i = 0; i < 8; i++) raw_[i] = barRev_ ? in.raw[7 - i] : in.raw[i];
    bool battLow = sampleBattery(now, in.vbatPinMv);
    computeSensors();
    if (state_ == CAL) calSample();

    Button::Event se = btnStart_.update(now, in.startPressed);
    Button::Event me = btnMode_.update(now, in.modePressed);

    // Priority: stop request (button, console, web) > low battery > supply/run limits > state logic.
    bool stopBtn = se == Button::HELD && active();
    if (stopBtn) btnStart_.consume();
    bool stop = stopBtn || (stopReq_ && active());
    stopReq_ = false;
    if (stop) {
      stopWith(stopBtn ? "button" : "stop");
    } else if (battLow && state_ != LOW_BATT) {
      reason_ = "low battery";
      enter(LOW_BATT);
    } else if (active() && dutyMax_ == 0) {
      stopWith("vbat");
    } else if (runState() && elapsed(now, runT0_, RUN_MAX_MS)) {
      stopWith("timeout");
    } else {
      step(now, se, me);
    }

    compose(now);
    if (sensePending_ && elapsed(now, senseT_, SENSE_SETTLE_MS)) { sensePending_ = false; formatSensors(); }
    return out_;
  }

  // ---- serial console: one character at a time; replies via reply(), async messages via event() ----
  void feed(char c) {
    if (c == '\r') return;
    if (c == '\n') {
      if (over_) setReply("ERR ?");
      else if (lineLen_ > 0) { line_[lineLen_] = 0; command(line_, SRC_CONSOLE); }
      memset(line_, 0, sizeof(line_));  // the line may hold a password
      lineLen_ = 0; over_ = false;
      return;
    }
    if (lineLen_ >= CONSOLE_LINE_MAX) { over_ = true; return; }
    line_[lineLen_++] = c;
  }
  const char* reply() const { return reply_[0] ? reply_ : 0; }
  void clearReply() { reply_[0] = 0; }
  const char* event() const { return event_[0] ? event_ : 0; }
  void clearEvent() { event_[0] = 0; }

  // One command line from the console or the web API (web: only the commands of spec section 7). Returns reply_.
  const char* command(const char* line, Source src) {
    reply_[0] = 0;
    const char* sp = strchr(line, ' ');
    size_t n = sp ? (size_t)(sp - line) : strlen(line);
    const char* args = sp ? sp + 1 : line + n;
    enum Cmd { C_NONE, C_HELP, C_STATUS, C_SENSORS, C_CAL, C_MODE, C_START, C_STOP, C_DRIVE, C_SET, C_GET, C_SAVE,
               C_PATH, C_WIFI } c = C_NONE;
    static const char* const names[] = {"", "help", "status", "sensors", "cal", "mode", "start", "stop", "drive",
                                        "set", "get", "save", "path", "wifi"};
    for (int i = 1; i <= C_WIFI; i++)
      if (strlen(names[i]) == n && !strncmp(line, names[i], n)) c = (Cmd)i;
    if (c == C_NONE) return setReply("ERR ?");
    if (src == SRC_WEB && (c == C_HELP || c == C_SENSORS || c == C_WIFI)) return setReply("ERR ?");
    bool noArgs = *args == 0;
    bool always = c == C_HELP || c == C_STATUS || c == C_SENSORS || c == C_GET || c == C_STOP ||
                  (c == C_PATH && noArgs);
    if (!always && state_ != IDLE) return setReply("ERR busy");
    switch (c) {
      case C_HELP:
        if (!noArgs) return setReply("ERR ?");
        return setReply("help status sensors cal mode line|learn|run start stop drive <l> <r> <ms> set <name> <v> get "
                        "save path [clear] wifi <password>|off");
      case C_STATUS:
        if (!noArgs) return setReply("ERR ?");
        snprintf(reply_, sizeof(reply_), "state=%s mode=%s vbat=%u.%02u duty_max=%u path=%s reason=%s",
                 stateName(state_), modeName(mode_), (unsigned)(vbatMv_ / 1000), (unsigned)((vbatMv_ % 1000) / 10),
                 (unsigned)dutyMax_, path_, reason_);
        return reply_;
      case C_SENSORS:
        if (!noArgs) return setReply("ERR ?");
        senseWindow();
        sensePending_ = true; senseT_ = now_;
        return reply_;  // the reading follows as an event once the IR LEDs have settled
      case C_CAL: {
        if (!noArgs) return setReply("ERR ?");
        const char* e = tryCal();
        return setReply(e ? e : "OK");
      }
      case C_MODE:
        if (!strcmp(args, "line")) mode_ = MODE_LINE;
        else if (!strcmp(args, "learn")) mode_ = MODE_LEARN;
        else if (!strcmp(args, "run")) mode_ = MODE_RUN;
        else return setReply("ERR ?");
        return setReply("OK");
      case C_START: {
        if (!noArgs) return setReply("ERR ?");
        const char* e = tryStart();
        return setReply(e ? e : "OK");
      }
      case C_STOP:
        if (!noArgs) return setReply("ERR ?");
        bench_ = false;
        if (active()) stopReq_ = true;                                         // acts on the next tick
        else if (state_ == STOPPED || state_ == GOAL || state_ == LOST) enter(IDLE);  // acknowledge
        return setReply("OK");
      case C_DRIVE: {
        int32_t l, r, ms;
        const char* a = args;
        if (!parseInt(a, l) || !parseInt(a, r) || !parseInt(a, ms) || *a) return setReply("ERR ?");
        if (l < -100 || l > 100 || r < -100 || r > 100 || ms < 1 || ms > (int32_t)BENCH_MAX_MS)
          return setReply("ERR range");
        if (dutyMax_ == 0) return setReply("ERR vbat");
        bench_ = true; benchFresh_ = true; benchL_ = (int16_t)l; benchR_ = (int16_t)r; benchMs_ = (uint32_t)ms;
        return setReply("OK");
      }
      case C_SET: {
        const char* vs = strchr(args, ' ');
        if (!vs) return setReply("ERR ?");
        int idx = -1;
        for (int i = 0; i < P_COUNT; i++)
          if (strlen(PARAMS[i].name) == (size_t)(vs - args) && !strncmp(args, PARAMS[i].name, vs - args)) idx = i;
        float x;
        if (idx < 0 || !parseNum(vs + 1, x)) return setReply("ERR ?");
        if (!Tuning::valid(idx, x)) return setReply("ERR range");
        tune_.v[idx] = x;
        return setReply("OK");
      }
      case C_GET: {
        if (!noArgs) return setReply("ERR ?");
        char* p = reply_;
        size_t left = sizeof(reply_);
        for (int i = 0; i < P_COUNT; i++) {
          int w = PARAMS[i].integer ? snprintf(p, left, "%s%s=%ld", i ? " " : "", PARAMS[i].name, (long)tune_.v[i])
                                    : snprintf(p, left, "%s%s=%g", i ? " " : "", PARAMS[i].name, (double)tune_.v[i]);
          if (w < 0 || (size_t)w >= left) break;
          p += w; left -= (size_t)w;
        }
        return reply_;
      }
      case C_SAVE:
        if (!noArgs) return setReply("ERR ?");
        saveBits_ |= SAVE_TUNING | SAVE_MODE;
        return setReply("OK");
      case C_PATH:
        if (noArgs) { snprintf(reply_, sizeof(reply_), "path=%s", path_); return reply_; }
        if (strcmp(args, "clear")) return setReply("ERR ?");
        path_[0] = 0; pathLen_ = 0; saveBits_ |= SAVE_PATH;
        return setReply("OK");
      case C_WIFI: {
        if (!strcmp(args, "off")) { memset(wifi_, 0, sizeof(wifi_)); saveBits_ |= SAVE_WIFI; return setReply("OK"); }
        if (!validPassword(args)) return setReply("ERR len");
        memset(wifi_, 0, sizeof(wifi_));
        strcpy(wifi_, args);
        saveBits_ |= SAVE_WIFI;
        return setReply("OK");
      }
      default: return setReply("ERR ?");
    }
  }

  // ---- stored settings (the .ino reads/writes NVS) ----
  uint8_t takeSave() { uint8_t b = saveBits_; saveBits_ = 0; return b; }
  const Calibration& calibration() const { return cal_; }
  const Tuning& tuning() const { return tune_; }
  Mode mode() const { return mode_; }
  const char* path() const { return path_; }
  const char* wifiPassword() const { return wifi_; }
  bool loadCalibration(const Calibration& c) {
    if (!c.valid || !c.spanOk()) return false;
    cal_ = c; calResult_ = 1; return true;
  }
  // Calibration state for the web page: "none" (never), "ok" (valid, last run passed or loaded), "failed" (last run
  // failed; an older valid calibration, if any, is still in use).
  const char* calStatus() const { return calResult_ == 2 ? "failed" : (cal_.valid ? "ok" : "none"); }
  bool loadTuning(const Tuning& t) {
    for (int i = 0; i < P_COUNT; i++) if (!Tuning::valid(i, t.v[i])) return false;
    tune_ = t; return true;
  }
  bool loadMode(uint8_t m) { if (m > MODE_RUN) return false; mode_ = (Mode)m; return true; }
  bool loadPath(const char* p) {
    size_t n = strlen(p);
    if (n > MAZE_PATH_MAX) return false;
    for (size_t i = 0; i < n; i++) if (!exitBit(p[i])) return false;  // L, S, R only
    memcpy(path_, p, n + 1); pathLen_ = (uint8_t)n; return true;
  }
  bool loadWifi(const char* p) {
    if (!validPassword(p)) return false;
    memset(wifi_, 0, sizeof(wifi_)); strcpy(wifi_, p); return true;
  }
  static bool validPassword(const char* p) {
    size_t n = strlen(p);
    if (n < 8 || n > 63) return false;
    for (size_t i = 0; i < n; i++) if (p[i] < 0x20 || p[i] > 0x7e) return false;
    return true;
  }

  // ---- read-only views (web status, tests) ----
  State state() const { return state_; }
  const char* reason() const { return reason_; }
  uint16_t dutyMax() const { return dutyMax_; }
  uint32_t vbatMv() const { return vbatMv_; }
  const int16_t* norm() const { return n_; }
  const uint16_t* raw() const { return raw_; }
  int32_t pos() const { return lineSeen_ ? pos_ : -1; }
  const char* learnPath() const { return learn_; }
  const char* rawRecord() const { return rawRec_; }
  uint8_t logLen() const { return logLen_; }
  const Decision& logAt(uint8_t i) const { return log_[i]; }
  uint16_t junctions() const { return junctions_; }
  uint32_t stateSince() const { return stateT_; }
  uint32_t inchMs() const { return inchMs_; }
  bool benchActive() const { return bench_; }
  void setInvert(bool l, bool r) { invL_ = l; invR_ = r; }
  void setBarReversed(bool r) { barRev_ = r; }
  // A web status poll in IDLE keeps the IR LEDs on for SENSE_HOLD_MS so the page shows live values.
  void senseWindow() { senseOn_ = true; senseFrom_ = now_; }

 private:
  bool active() const { return state_ >= CAL && state_ <= TURN; }        // CAL .. TURN
  bool runState() const { return state_ >= FOLLOW && state_ <= TURN; }   // FOLLOW .. TURN
  bool motorState() const { return state_ == CAL || runState(); }

  bool sampleBattery(uint32_t now, uint16_t pinMv) {
    uint32_t mv = pinToVbatMv(pinMv);
    if (!vInit_ || elapsed(now, lastV_, VBAT_PERIOD_MS)) {
      lastV_ = now;
      if (!vInit_) {
        vInit_ = true; filt8_ = mv * 8;
        vbatMv_ = mv;
        bootLow_ = mv >= VBAT_FAULT_MV && mv < VBAT_LOW_BOOT_MV;  // USB only (no pack) is not "low"
      } else {
        filt8_ = filt8_ - filt8_ / 8 + mv;
        vbatMv_ = filt8_ / 8;
      }
      dutyMax_ = dutyMaxForMv(vbatMv_);
      bool low = vbatMv_ >= VBAT_FAULT_MV && vbatMv_ < VBAT_LOW_RUN_MV;
      if (low) { if (!lowActive_) { lowActive_ = true; lowSince_ = now; } }
      else lowActive_ = false;
    }
    if (bootLow_) { bootLow_ = false; return true; }
    return lowActive_ && elapsed(now, lowSince_, VBAT_LOW_HOLD_MS);
  }

  void computeSensors() {
    for (int i = 0; i < 8; i++) {
      n_[i] = cal_.valid ? normalise(raw_[i], cal_.mn[i], cal_.mx[i]) : 0;
      b_[i] = n_[i] >= BLACK_TH;
    }
    lineSeen_ = linePosition(n_, pos_);
  }

  void enter(State s) {
    state_ = s; stateT_ = now_;
    bench_ = false;
  }
  void stopWith(const char* r) { reason_ = r; enter(STOPPED); }
  void lose(const char* r) { reason_ = r; enter(LOST); }
  void refuse() { refused_ = true; refuseT_ = now_; }

  const char* tryStart() {
    if (dutyMax_ == 0) return "ERR vbat";
    if (!cal_.valid) return "ERR cal";
    if (mode_ == MODE_RUN && pathLen_ == 0) return "ERR path";
    enter(COUNTDOWN);
    cdT0_ = now_;
    return 0;
  }
  const char* tryCal() {
    if (dutyMax_ == 0) return "ERR vbat";
    enter(CAL);
    for (int i = 0; i < 8; i++) { work_.mn[i] = 0xFFFF; work_.mx[i] = 0; }
    return 0;
  }
  void calSample() {
    if (!elapsed(now_, stateT_, SENSE_SETTLE_MS)) return;  // IR LEDs switched on at CAL entry
    for (int i = 0; i < 8; i++) {
      if (raw_[i] < work_.mn[i]) work_.mn[i] = raw_[i];
      if (raw_[i] > work_.mx[i]) work_.mx[i] = raw_[i];
    }
  }
  void calFinish() {
    work_.valid = true;
    char* p = event_;
    size_t left = sizeof(event_);
    if (work_.spanOk()) {
      cal_ = work_;
      calResult_ = 1;
      saveBits_ |= SAVE_CAL;
      int w = snprintf(p, left, "cal min=");
      for (int i = 0; i < 8; i++) w += snprintf(p + w, left - w, "%s%u", i ? "," : "", (unsigned)cal_.mn[i]);
      w += snprintf(p + w, left - w, " max=");
      for (int i = 0; i < 8; i++) w += snprintf(p + w, left - w, "%s%u", i ? "," : "", (unsigned)cal_.mx[i]);
    } else {
      snprintf(p, left, "ERR cal");
      calResult_ = 2;
      refuse();
    }
    enter(IDLE);
  }
  int calPhase() const { return (int)((now_ - stateT_) / CAL_SWEEP_MS); }

  void beginRun() {
    runT0_ = now_; junctions_ = 0; pid_.reset(); lostActive_ = false; juncCnt_ = 0; deadCnt_ = 0; logLen_ = 0;
    if (mode_ == MODE_LINE) { enter(FOLLOW); return; }
    learn_[0] = 0; learnLen_ = 0; rawRec_[0] = 0; rawLen_ = 0; runIdx_ = 0;
    enter(M_FOLLOW);
  }

  void step(uint32_t now, Button::Event se, Button::Event me) {
    switch (state_) {
      case IDLE:
        if (bench_ && benchFresh_) { benchFresh_ = false; benchT_ = now; }
        if (bench_ && elapsed(now, benchT_, benchMs_)) bench_ = false;
        if (bench_ && se == Button::HELD) { bench_ = false; btnStart_.consume(); }
        if (se == Button::SHORT) { if (tryStart()) refuse(); }
        else if (se == Button::LONG) { if (tryCal()) refuse(); }
        if (state_ == IDLE && me == Button::SHORT) mode_ = (Mode)((mode_ + 1) % 3);
        break;
      case CAL:
        if (calPhase() >= 4) calFinish();
        break;
      case COUNTDOWN:
        if (elapsed(now, cdT0_, COUNTDOWN_MS)) beginRun();
        break;
      case FOLLOW:
        if (!lineSeen_) {
          if (!lostActive_) { lostActive_ = true; lostSince_ = now; }
          else if (elapsed(now, lostSince_, LOST_MS)) { searchLeft_ = pos_ < 3500; enter(SEARCH); }
        } else {
          lostActive_ = false;
        }
        break;
      case SEARCH:
        if (b_[2] || b_[3] || b_[4] || b_[5]) { pid_.reset(); lostActive_ = false; enter(FOLLOW); }
        else if (elapsed(now, stateT_, SEARCH_MS)) lose("line lost");
        break;
      case M_FOLLOW:
        mazeFollow(now);
        break;
      case INCH:
        cls_.frame(b_);
        if (elapsed(now, stateT_, inchMs_)) decide();
        break;
      case TURN: {
        bool centre = b_[3] || b_[4];
        if (!centre) turnLost_ = true;
        else if (turnLost_ && elapsed(now, stateT_, TURN_MIN_MS)) { toMazeFollow(); break; }
        if (elapsed(now, stateT_, TURN_MS_MAX)) lose("turn timeout");
        break;
      }
      case GOAL:
      case STOPPED:
      case LOST:
        if (se == Button::HELD) { btnStart_.consume(); enter(IDLE); }
        break;
      case LOW_BATT:
        break;
    }
  }

  void toMazeFollow() { pid_.reset(); juncCnt_ = 0; deadCnt_ = 0; lostActive_ = false; enter(M_FOLLOW); }

  void mazeFollow(uint32_t now) {
    bool side = b_[0] || b_[7], centre = b_[3] || b_[4];
    if (side && centre) {
      if (++juncCnt_ >= JUNC_CONFIRM) {
        cls_.reset();
        inchMs_ = (uint32_t)(INCH_MM * 1000.0f / tune_.v[P_INCH_SPEED] + 0.5f);
        enter(INCH);
        return;
      }
    } else {
      juncCnt_ = 0;
    }
    if (!lineSeen_) {
      bool centred = pos_ >= 3500 - CENTRE_BAND && pos_ <= 3500 + CENTRE_BAND;
      if (centred) {
        if (++deadCnt_ >= DEADEND_CONFIRM) { deadEnd(); return; }
      } else {
        deadCnt_ = 0;
      }
      if (!lostActive_) { lostActive_ = true; lostSince_ = now; }
      else if (elapsed(now, lostSince_, LOST_MS)) lose("line lost");
    } else {
      deadCnt_ = 0; lostActive_ = false;
    }
  }

  void logDecision(uint8_t ex, char c, bool rec) {
    if (logLen_ < LOG_MAX) { log_[logLen_].exits = ex; log_[logLen_].choice = c; log_[logLen_].recorded = rec; logLen_++; }
  }
  bool countJunction() {
    if (++junctions_ > JUNCTION_MAX) { stopWith("junctions"); return false; }
    return true;
  }
  bool record(char c) {
    if (learnLen_ + 1 > MAZE_PATH_MAX) { stopWith("path full"); return false; }
    learn_[learnLen_++] = c;
    if (rawLen_ < sizeof(rawRec_) - 1) { rawRec_[rawLen_++] = c; rawRec_[rawLen_] = 0; }
    shortenTail(learn_, learnLen_);
    return true;
  }

  void deadEnd() {
    if (!countJunction()) return;
    logDecision(0, 'B', true);
    if (mode_ != MODE_LEARN) { lose("path mismatch"); return; }
    if (!record('B')) return;
    startTurn('B');
  }

  void decide() {
    if (!countJunction()) return;
    if (cls_.goal(b_)) {
      if (mode_ == MODE_LEARN) {
        memcpy(path_, learn_, (size_t)learnLen_ + 1); pathLen_ = learnLen_; saveBits_ |= SAVE_PATH;
      } else if (runIdx_ != pathLen_) {
        lose("path mismatch"); return;
      }
      reason_ = "goal";
      enter(GOAL);
      return;
    }
    uint8_t ex = cls_.exits(b_);
    uint8_t n = exitCount(ex);
    if (n == 0) { junctions_--; deadEnd(); return; }  // branch flag lost during the inch: treat as dead end
    char c;
    if (n >= 2 && mode_ == MODE_RUN) {
      if (runIdx_ >= pathLen_ || !(ex & exitBit(path_[runIdx_]))) { logDecision(ex, '?', false); lose("path mismatch"); return; }
      c = path_[runIdx_++];
    } else {
      c = leftHand(ex);  // LEARN, or a forced corner in RUN
    }
    logDecision(ex, c, n >= 2);
    if (n >= 2 && mode_ == MODE_LEARN && !record(c)) return;
    if (c == 'S') toMazeFollow();
    else startTurn(c);
  }

  void startTurn(char c) { turnDir_ = c; turnLost_ = !(b_[3] || b_[4]); enter(TURN); }

  void wanted(float& l, float& r) {
    l = r = 0;
    float tp = tune_.v[P_TURN_PCT];
    switch (state_) {
      case IDLE:
        if (bench_) { l = benchL_; r = benchR_; }
        break;
      case CAL: {
        int ph = calPhase();
        bool left = ph == 0 || ph == 3;  // sweeps: left, right, right, left
        l = left ? -CAL_PCT : CAL_PCT; r = -l;
        break;
      }
      case FOLLOW:
      case M_FOLLOW: {
        float base = tune_.v[state_ == FOLLOW ? P_LINE_PCT : P_MAZE_PCT];
        float corr = pid_.step((float)(pos_ - 3500), tune_);
        l = base + corr; r = base - corr;
        break;
      }
      case SEARCH:
        l = searchLeft_ ? -tp : tp; r = -l;
        break;
      case INCH:
        l = r = tune_.v[P_INCH_PCT];
        break;
      case TURN:
        l = turnDir_ == 'R' ? tp : -tp; r = -l;  // L and B spin left, R spins right
        break;
      default: break;
    }
    if (l > 100) l = 100;
    if (l < -100) l = -100;
    if (r > 100) r = 100;
    if (r < -100) r = -100;
  }

  static int16_t crossZero(int16_t want, int16_t prev) {
    if ((want > 0 && prev < 0) || (want < 0 && prev > 0)) return 0;  // through 0 for one loop
    return want;
  }

  void compose(uint32_t now) {
    bool drive = motorState() || (state_ == IDLE && bench_);
    out_.brakeL = out_.brakeR = false;
    if (drive && dutyMax_ > 0) {
      float l, r;
      wanted(l, r);
      int16_t dl = pctToDuty(l, dutyMax_), dr = pctToDuty(r, dutyMax_);
      if (invL_) dl = (int16_t)-dl;
      if (invR_) dr = (int16_t)-dr;
      out_.dutyL = crossZero(dl, prevL_);
      out_.dutyR = crossZero(dr, prevR_);
      out_.stby = true;
      driving_ = true; braking_ = false;
    } else {
      if (driving_) { driving_ = false; braking_ = true; brakeT_ = now; }
      if (braking_ && !elapsed(now, brakeT_, BRAKE_MS)) {
        out_.brakeL = out_.brakeR = true; out_.stby = true;
      } else {
        braking_ = false; out_.stby = false;
      }
      out_.dutyL = out_.dutyR = 0;
    }
    prevL_ = out_.dutyL; prevR_ = out_.dutyR;
    if (senseOn_ && elapsed(now, senseFrom_, SENSE_HOLD_MS)) senseOn_ = false;
    out_.ledOn = active() || senseOn_;
    colour(now);
  }

  void setRgb(uint8_t r, uint8_t g, uint8_t b) { out_.r = r; out_.g = g; out_.b = b; }
  void modeColour(uint8_t k) {  // k = brightness 0..255
    if (mode_ == MODE_LINE) setRgb(0, 0, k);
    else if (mode_ == MODE_LEARN) setRgb(k, (uint8_t)(k * 180 / 255), 0);
    else setRgb(0, k, 0);
  }
  void colour(uint32_t now) {
    uint32_t t = now - stateT_;
    if (refused_ && !elapsed(now, refuseT_, 600)) { setRgb(((now - refuseT_) / 100) % 2 ? 0 : 255, 0, 0); return; }
    refused_ = false;
    switch (state_) {
      case IDLE: {
        if (mode_ == MODE_RUN && pathLen_ == 0) { modeColour((now % 500) < 250 ? 255 : 0); break; }  // 2 Hz
        uint32_t ph = now % 1000;  // 1 Hz breathing, 10..100 %
        uint32_t tri = ph < 500 ? ph : 1000 - ph;
        modeColour((uint8_t)(25 + tri * 230 / 500));
        break;
      }
      case CAL: setRgb(128, 0, 255); break;
      case COUNTDOWN: if (t % 250 < 125) setRgb(255, 255, 255); else setRgb(0, 0, 0); break;  // 4 Hz
      case FOLLOW: case M_FOLLOW: modeColour(255); break;
      case SEARCH: setRgb(255, 80, 0); break;
      case INCH: case TURN: setRgb(0, 255, 255); break;
      case GOAL: if (t % 500 < 250) setRgb(0, 255, 0); else setRgb(255, 255, 255); break;
      case STOPPED: setRgb(255, 0, 0); break;
      case LOST: if (t % 500 < 250) setRgb(255, 0, 0); else setRgb(0, 0, 0); break;      // 2 Hz
      case LOW_BATT: if (t % 125 < 62) setRgb(255, 0, 0); else setRgb(0, 0, 0); break;  // 8 Hz
    }
  }

  void formatSensors() {
    char* p = event_;
    size_t left = sizeof(event_);
    int w = snprintf(p, left, "raw=");
    for (int i = 0; i < 8; i++) w += snprintf(p + w, left - w, "%s%u", i ? "," : "", (unsigned)raw_[i]);
    w += snprintf(p + w, left - w, " norm=");
    for (int i = 0; i < 8; i++) w += snprintf(p + w, left - w, "%s%d", i ? "," : "", (int)n_[i]);
    snprintf(p + w, left - w, " pos=%ld", (long)(lineSeen_ ? pos_ : -1));
  }

  const char* setReply(const char* s) {
    strncpy(reply_, s, sizeof(reply_) - 1);
    reply_[sizeof(reply_) - 1] = 0;
    return reply_;
  }

  // One integer token followed by a space or the end; long digit runs saturate (-> range error).
  static bool parseInt(const char*& s, int32_t& v) {
    bool neg = false;
    if (*s == '-') { neg = true; s++; }
    if (*s < '0' || *s > '9') return false;
    int32_t x = 0;
    while (*s >= '0' && *s <= '9') { if (x < 100000) x = x * 10 + (*s - '0'); s++; }
    if (*s == ' ') s++;
    else if (*s != 0) return false;
    v = neg ? -x : x;
    return true;
  }
  // Decimal number: [-]digits[.digits] or [-].digits, nothing after it.
  static bool parseNum(const char* s, float& out) {
    bool neg = false;
    if (*s == '-') { neg = true; s++; }
    double v = 0, scale = 1;
    int digits = 0;
    while (*s >= '0' && *s <= '9') { if (v < 1e9) v = v * 10 + (*s - '0'); s++; digits++; }
    if (*s == '.') {
      s++;
      while (*s >= '0' && *s <= '9') { if (scale > 1e-9) { scale /= 10; v += (*s - '0') * scale; } s++; digits++; }
    }
    if (digits == 0 || *s) return false;
    out = (float)(neg ? -v : v);
    return true;
  }

  State state_;
  Mode mode_;
  uint32_t now_, stateT_;
  const char* reason_;
  Button btnStart_, btnMode_;
  Tuning tune_;
  Calibration cal_, work_;
  uint8_t calResult_ = 0;
  Pid pid_;
  JunctionClassifier cls_;
  Outputs out_;
  // battery
  bool vInit_, bootLow_, lowActive_;
  uint32_t filt8_, vbatMv_, lastV_, lowSince_ = 0;
  uint16_t dutyMax_;
  // sensors
  uint16_t raw_[8];
  int16_t n_[8];
  bool b_[8];
  int32_t pos_;
  bool lineSeen_;
  bool senseOn_, sensePending_;
  uint32_t senseFrom_ = 0, senseT_ = 0;
  // run
  uint32_t cdT0_ = 0, runT0_ = 0, lostSince_ = 0, inchMs_ = 0;
  bool lostActive_ = false, searchLeft_ = false, turnLost_ = false;
  uint8_t juncCnt_ = 0, deadCnt_ = 0;
  char turnDir_ = 'L';
  uint16_t junctions_ = 0;
  char path_[MAZE_PATH_MAX + 1], learn_[MAZE_PATH_MAX + 1], rawRec_[2 * MAZE_PATH_MAX + 1];
  uint8_t pathLen_, learnLen_, rawLen_, runIdx_ = 0;
  Decision log_[LOG_MAX];
  uint8_t logLen_;
  // motors
  bool bench_, benchFresh_, braking_, driving_, invL_, invR_, barRev_;
  int16_t benchL_ = 0, benchR_ = 0, prevL_, prevR_;
  uint32_t benchT_ = 0, benchMs_ = 0, brakeT_ = 0;
  // commands
  bool stopReq_, refused_;
  uint32_t refuseT_;
  char wifi_[64];
  uint8_t saveBits_;
  char line_[CONSOLE_LINE_MAX + 1];
  uint8_t lineLen_;
  bool over_;
  char reply_[200];
  char event_[200];
};

}  // namespace lm
