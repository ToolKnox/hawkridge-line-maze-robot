// Line Maze Robot firmware - constants (docs/firmware-spec.md section 9).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// Values marked "tuning" are the defaults of the run-time tuning values (console "set", web page, NVS "save").
#pragma once

// Timing
#define LOOP_MS 2u               // control loop period (500 Hz)
#define VBAT_PERIOD_MS 100u      // battery sample period, exponential filter alpha = 1/8
#define BRAKE_MS 50u             // a stop brakes this long, then coasts with STBY LOW
#define DEBOUNCE_MS 30u
#define PRESS_MIN_MS 50u         // a press counts once held this long (stop acts here)
#define LONG_PRESS_MS 2000u
#define COUNTDOWN_MS 1000u       // from the START release to the first motor movement
#define RUN_MAX_MS 300000u       // a run stops after 5 min (reason "timeout")
#define BENCH_MAX_MS 1000u       // console "drive" limit
#define SENSE_SETTLE_MS 5u       // IR LEDs on -> first valid reading (console "sensors")
#define SENSE_HOLD_MS 500u       // IR LEDs stay on this long after "sensors" or a web status poll in IDLE

// Battery (millivolts at the pack, VBAT = pin mV x 43 / 10)
#define V_MOTOR_MAX_MV 6000u     // N20 motors are 6 V parts
#define VBAT_LOW_BOOT_MV 6600u
#define VBAT_LOW_RUN_MV 6400u
#define VBAT_LOW_HOLD_MS 2000u
#define VBAT_FAULT_MV 4000u      // below this: divider fault or USB only -> duty_max 0, running refused
#define VBAT_DIV_NUM 43u
#define VBAT_DIV_DEN 10u

// Sensor bar
#define BLACK_TH 500             // normalised 0..1000, black when >=
#define NOISE_TH 50              // channels below this are ignored for the line position
#define CENTRE_BAND 1000         // |pos - 3500| <= this counts as "centred" (dead-end test)
#define CAL_PCT 35
#define CAL_SWEEP_MS 400u        // four sweeps: left, right, right, left
#define CAL_MIN_SPAN_MV 300
#define BAR_REVERSED 0           // 1 = channel 1 is on the robot's right

// Line and maze
#define LOST_MS 150u
#define SEARCH_MS 1500u
#define DEADEND_CONFIRM 3        // loops with no line while centred
#define JUNC_CONFIRM 2           // loops with a side branch while the centre is black
#define INCH_MM 45               // sensor row ahead of the axle (cad/params.py SENSOR_Y)
#define TURN_MIN_MS 120u
#define TURN_MS_MAX 1500u
#define GOAL_FRACTION_PCT 80
#define MAZE_PATH_MAX 64         // spec PATH_MAX (renamed: newlib's syslimits.h defines PATH_MAX)
#define JUNCTION_MAX 200

// Motors (LEDC)
#define PWM_HZ 20000u
#define PWM_BITS 10
#define DUTY_FULL 1023
#define MOTOR_L_INVERT 0
#define MOTOR_R_INVERT 0

// Console: spec LINE_MAX, renamed (newlib defines LINE_MAX); 72 so that "wifi " + a 63-character password fits
#define CONSOLE_LINE_MAX 72

// On-board RGB LED: GPIO38 on DevKitC-1 v1.1, GPIO48 on v1.0 boards
#define RGB_PIN 38
#define RGB_BRIGHT 40            // 0..255 scale applied in the .ino (the LED is very bright)

// Tuning defaults
#define DEF_KP 0.012f
#define DEF_KI 0.0f
#define DEF_KD 0.15f
#define DEF_I_MAX 2000.0f
#define DEF_LINE_PCT 45
#define DEF_MAZE_PCT 30
#define DEF_INCH_PCT 30
#define DEF_TURN_PCT 40
#define DEF_INCH_SPEED 150       // inch_speed_mm_s, measured with "drive 30 30 1000"
