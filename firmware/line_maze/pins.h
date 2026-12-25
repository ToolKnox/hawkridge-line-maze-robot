// Line Maze Robot firmware - pin map (docs/firmware-spec.md section 1 == cad/wiring.py PINS).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
#pragma once
#include "config.h"

// Sensor bar outputs, channel 1 (robot's left) .. channel 8 (robot's right); all on ADC1
static const int PIN_LINE[8] = {1, 2, 4, 5, 6, 7, 8, 9};
#define PIN_VBAT 10   // divider 33 k / 10 k, ADC1_CH9
#define PIN_LEDON 18  // sensor bar IR LEDs, HIGH = on
#define PIN_START 21  // button to GND, INPUT_PULLUP
#define PIN_MODE 40   // button to GND, INPUT_PULLUP
#define PIN_RGB RGB_PIN

// TB6612FNG: A = left motor, B = right motor
#define PIN_AIN1 11
#define PIN_AIN2 12
#define PIN_PWMA 13
#define PIN_STBY 14
#define PIN_BIN1 15
#define PIN_BIN2 16
#define PIN_PWMB 17
