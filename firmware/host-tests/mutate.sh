#!/bin/bash
# Mutation check for maze_logic.h: each mutant changes one rule with sed; the host tests must fail for every one.
# Usage: host-tests/mutate.sh [workdir]   (default: ${TMPDIR:-/tmp}/maze-mut; nothing is written next to the sources)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$HERE/../line_maze
W=${1:-${TMPDIR:-/tmp}/maze-mut}
MAZE_JSON=${MAZE_JSON:-$HERE/../../docs/test-maze.json}
mkdir -p "$W"
cp "$SRC/config.h" "$W/config.h"

esc() { printf '%s' "$1" | sed -e 's/[]\/$*.^[]/\\&/g'; }
escr() { printf '%s' "$1" | sed -e 's/[\/&]/\\&/g'; }

killed=0
total=0
mut() {  # name, exact text, replacement
  local name=$1 a=$2 b=$3 n
  total=$((total + 1))
  n=$(grep -cF -- "$a" "$SRC/maze_logic.h")
  if [ "$n" != 1 ]; then
    echo "$name: PATTERN FOUND $n TIMES (script error)"
    return
  fi
  sed -e "s/$(esc "$a")/$(escr "$b")/" "$SRC/maze_logic.h" > "$W/maze_logic.h"
  if cmp -s "$SRC/maze_logic.h" "$W/maze_logic.h"; then
    echo "$name: NOT APPLIED (script error)"
    return
  fi
  if ! g++ -std=c++11 -O1 -I"$W" -DMAZE_JSON="\"$MAZE_JSON\"" -o "$W/t" "$HERE/test_maze_logic.cpp" -lm 2> "$W/cc.log"; then
    echo "$name: killed (does not compile)"
    killed=$((killed + 1))
    return
  fi
  local res last
  res=$(timeout 300 "$W/t")
  local rc=$?
  last=$(printf '%s\n' "$res" | tail -1)
  if [ $rc -ne 0 ]; then
    echo "$name: killed ($last)"
    killed=$((killed + 1))
  else
    echo "$name: SURVIVED ($last)"
  fi
}

mut "shortening angle +90" "turnFor(angleOf(p[len - 3]) + 180 + angleOf(p[len - 1]))" "turnFor(angleOf(p[len - 3]) + 90 + angleOf(p[len - 1]))"
mut "left-hand order S before L" "if (exits & EX_L) return 'L';" "if ((exits & EX_L) && !(exits & EX_S)) return 'L';"
mut "goal fraction 50 %" "(uint32_t)allBlack_ * 100u >= (uint32_t)GOAL_FRACTION_PCT * loops_" "(uint32_t)allBlack_ * 100u >= (uint32_t)50 * loops_"
mut "no duty cap" "uint32_t d = (uint32_t)DUTY_FULL * V_MOTOR_MAX_MV / mv;" "uint32_t d = (uint32_t)DUTY_FULL;"
mut "sense fault full duty" "if (mv < VBAT_FAULT_MV) return 0;" "if (mv < VBAT_FAULT_MV) return DUTY_FULL;"
mut "stop on release only" "bool stopBtn = se == Button::HELD && active();" "bool stopBtn = se == Button::SHORT && active();"
mut "millis wrap unsafe" "return (uint32_t)(now - start) >= interval;" "return now >= start + interval;"
mut "countdown 900 ms" "if (elapsed(now, cdT0_, COUNTDOWN_MS)) beginRun();" "if (elapsed(now, cdT0_, COUNTDOWN_MS - 100)) beginRun();"
mut "no 2 s low-battery hold" "return lowActive_ && elapsed(now, lowSince_, VBAT_LOW_HOLD_MS);" "return lowActive_;"
mut "boot low battery ignored" "bootLow_ = mv >= VBAT_FAULT_MV && mv < VBAT_LOW_BOOT_MV;" "bootLow_ = false;"
mut "USB only counts as low" "bool low = vbatMv_ >= VBAT_FAULT_MV && vbatMv_ < VBAT_LOW_RUN_MV;" "bool low = vbatMv_ < VBAT_LOW_RUN_MV;"
mut "junction after one loop" "if (++juncCnt_ >= JUNC_CONFIRM) {" "if (++juncCnt_ >= 1) {"
mut "dead end after one loop" "if (++deadCnt_ >= DEADEND_CONFIRM) { deadEnd(); return; }" "if (++deadCnt_ >= 1) { deadEnd(); return; }"
mut "turn need not leave the line" "turnLost_ = !(b_[3] || b_[4]);" "turnLost_ = true;"
mut "no TURN_MIN_MS" "else if (turnLost_ && elapsed(now, stateT_, TURN_MIN_MS)) { toMazeFollow(); break; }" "else if (turnLost_) { toMazeFollow(); break; }"
mut "corners recorded" "if (n >= 2 && mode_ == MODE_LEARN && !record(c)) return;" "if (n >= 1 && mode_ == MODE_LEARN && !record(c)) return;"
mut "RUN ignores unavailable letter" "if (runIdx_ >= pathLen_ || !(ex & exitBit(path_[runIdx_])))" "if (runIdx_ >= pathLen_)"
mut "RUN goal with letters left" "} else if (runIdx_ != pathLen_) {" "} else if (false) {"
mut "no zero crossing" "if ((want > 0 && prev < 0) || (want < 0 && prev > 0)) return 0;" "if (false) return 0;"
mut "brake without STBY" "out_.brakeL = out_.brakeR = true; out_.stby = true;" "out_.brakeL = out_.brakeR = true; out_.stby = false;"
mut "bench 2000 ms" "ms > (int32_t)BENCH_MAX_MS)" "ms > 2000)"
mut "busy states accept" "if (!always && state_ != IDLE) return setReply(\"ERR busy\");" "if (false) return setReply(\"ERR busy\");"
mut "web may set wifi" "c == C_SENSORS || c == C_WIFI))" "c == C_SENSORS))"
mut "64-character password" "if (n < 8 || n > 63) return false;" "if (n < 8 || n > 64) return false;"
mut "over-long line truncated" "if (lineLen_ >= CONSOLE_LINE_MAX) { over_ = true; return; }" "if (lineLen_ >= CONSOLE_LINE_MAX) { return; }"
mut "motors always driven" "bool drive = motorState() || (state_ == IDLE && bench_);" "bool drive = true;"
mut "IR LEDs always on" "out_.ledOn = active() || senseOn_;" "out_.ledOn = true;"
mut "search turns the wrong way" "searchLeft_ = pos_ < 3500;" "searchLeft_ = pos_ > 3500;"
mut "inch half as long" "INCH_MM * 1000.0f / tune_.v[P_INCH_SPEED]" "INCH_MM * 500.0f / tune_.v[P_INCH_SPEED]"
mut "calibration accepts a dead channel" "if ((int32_t)mx[i] - (int32_t)mn[i] < CAL_MIN_SPAN_MV) return false;" "if ((int32_t)mx[i] - (int32_t)mn[i] < 0) return false;"
mut "run limit doubled" "elapsed(now, runT0_, RUN_MAX_MS)" "elapsed(now, runT0_, RUN_MAX_MS * 2)"
mut "path limit +5" "if (learnLen_ + 1 > MAZE_PATH_MAX)" "if (learnLen_ + 1 > MAZE_PATH_MAX + 5)"
mut "junction limit +5" "if (++junctions_ > JUNCTION_MAX)" "if (++junctions_ > JUNCTION_MAX + 5)"

echo "$killed/$total mutants killed"
[ "$killed" = "$total" ]
