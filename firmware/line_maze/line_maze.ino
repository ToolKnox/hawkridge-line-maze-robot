// Line Maze Robot firmware - ESP32-S3-DevKitC-1 (FQBN esp32:esp32:esp32s3), docs/firmware-spec.md.
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
//
// This file only maps pins, ADC, LEDC, Wi-Fi and NVS. Every decision is made in maze_logic.h (host-tested).
// Core 1 (loop): 2 ms control step + USB-UART console. Core 0 (web task): access point + web page.
#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <esp_task_wdt.h>

#include "config.h"
#include "maze_logic.h"
#include "pins.h"
#include "web_page.h"

static lm::Robot robot;
static SemaphoreHandle_t robotLock;
static Preferences prefs;
static WebServer server(80);
static volatile bool apRestart = true;
static uint32_t nextUs;
static uint8_t lastRgb[3] = {1, 1, 1};

static const char* NVS_NS = "linemaze";

static void driveMotor(int in1, int in2, int pwm, int16_t duty, bool brake) {
  if (brake) {
    digitalWrite(in1, HIGH); digitalWrite(in2, HIGH); ledcWrite(pwm, DUTY_FULL);
  } else if (duty > 0) {
    digitalWrite(in1, HIGH); digitalWrite(in2, LOW); ledcWrite(pwm, (uint32_t)duty);
  } else if (duty < 0) {
    digitalWrite(in1, LOW); digitalWrite(in2, HIGH); ledcWrite(pwm, (uint32_t)(-duty));
  } else {
    ledcWrite(pwm, 0); digitalWrite(in1, LOW); digitalWrite(in2, LOW);  // coast
  }
}

static void writeOutputs(const lm::Outputs& o) {
  if (!o.stby) digitalWrite(PIN_STBY, LOW);  // disable first, then set the bridge
  driveMotor(PIN_AIN1, PIN_AIN2, PIN_PWMA, o.dutyL, o.brakeL);
  driveMotor(PIN_BIN1, PIN_BIN2, PIN_PWMB, o.dutyR, o.brakeR);
  if (o.stby) digitalWrite(PIN_STBY, HIGH);
  digitalWrite(PIN_LEDON, o.ledOn ? HIGH : LOW);
  uint8_t c[3] = {(uint8_t)(o.r * RGB_BRIGHT / 255), (uint8_t)(o.g * RGB_BRIGHT / 255),
                  (uint8_t)(o.b * RGB_BRIGHT / 255)};
  if (memcmp(c, lastRgb, 3)) { rgbLedWrite(PIN_RGB, c[0], c[1], c[2]); memcpy(lastRgb, c, 3); }
}

static void loadSettings() {
  prefs.begin(NVS_NS, true);
  lm::Calibration cal;
  if (prefs.getBytes("cal", &cal, sizeof(cal)) == sizeof(cal)) robot.loadCalibration(cal);
  lm::Tuning t;
  if (prefs.getBytes("tune", &t, sizeof(t)) == sizeof(t)) robot.loadTuning(t);
  robot.loadMode(prefs.getUChar("mode", 0));
  robot.loadPath(prefs.getString("path", "").c_str());
  robot.loadWifi(prefs.getString("wifi", "").c_str());
  prefs.end();
}

// Called with copies made under the lock; runs only after a save/cal/wifi/path command or at the goal.
static void saveSettings(uint8_t bits, const lm::Calibration& cal, const lm::Tuning& t, uint8_t mode,
                         const char* path, const char* wifi) {
  prefs.begin(NVS_NS, false);
  if (bits & lm::SAVE_CAL) prefs.putBytes("cal", &cal, sizeof(cal));
  if (bits & lm::SAVE_TUNING) prefs.putBytes("tune", &t, sizeof(t));
  if (bits & lm::SAVE_MODE) prefs.putUChar("mode", mode);
  if (bits & lm::SAVE_PATH) prefs.putString("path", path);
  if (bits & lm::SAVE_WIFI) prefs.putString("wifi", wifi);
  prefs.end();
}

// ---- web (core 0) ----
static void sendJson(const String& s) { server.send(200, "application/json", s); }

static void handleStatus() {
  char buf[640];
  xSemaphoreTake(robotLock, portMAX_DELAY);
  if (robot.state() == lm::IDLE) robot.senseWindow();
  const int16_t* n = robot.norm();
  const lm::Tuning& t = robot.tuning();
  int w = snprintf(buf, sizeof(buf),
                   "{\"state\":\"%s\",\"mode\":\"%s\",\"vbat\":\"%u.%02u\",\"duty_max\":%u,\"path\":\"%s\","
                   "\"reason\":\"%s\",\"cal\":\"%s\",\"pos\":%ld,\"norm\":[%d,%d,%d,%d,%d,%d,%d,%d],\"tune\":{",
                   lm::stateName(robot.state()), lm::modeName(robot.mode()), (unsigned)(robot.vbatMv() / 1000),
                   (unsigned)((robot.vbatMv() % 1000) / 10), (unsigned)robot.dutyMax(), robot.path(), robot.reason(),
                   robot.calStatus(), (long)robot.pos(), n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
  for (int i = 0; i < lm::P_COUNT && w > 0 && w < (int)sizeof(buf); i++)
    w += snprintf(buf + w, sizeof(buf) - w, "%s\"%s\":%g", i ? "," : "", lm::PARAMS[i].name, (double)t.v[i]);
  xSemaphoreGive(robotLock);
  if (w > 0 && w < (int)sizeof(buf) - 3) { buf[w++] = '}'; buf[w++] = '}'; buf[w] = 0; }
  sendJson(buf);
}

static void webCommand(String line) {
  char reply[200];
  if (line.length() == 0 || line.length() > CONSOLE_LINE_MAX) {
    strcpy(reply, "ERR ?");
  } else {
    xSemaphoreTake(robotLock, portMAX_DELAY);
    strncpy(reply, robot.command(line.c_str(), lm::SRC_WEB), sizeof(reply) - 1);
    reply[sizeof(reply) - 1] = 0;
    robot.clearReply();
    xSemaphoreGive(robotLock);
  }
  sendJson(String("{\"reply\":\"") + reply + "\"}");
}

static void handleCmd() { webCommand(server.arg("plain")); }

static void handleSet() {
  String b = server.arg("plain");
  int eq = b.indexOf('=');
  if (eq <= 0) { sendJson("{\"reply\":\"ERR ?\"}"); return; }
  webCommand("set " + b.substring(0, eq) + " " + b.substring(eq + 1));
}

static void restartAp(bool& apOn) {
  char pass[64];
  xSemaphoreTake(robotLock, portMAX_DELAY);
  strncpy(pass, robot.wifiPassword(), sizeof(pass) - 1);
  pass[sizeof(pass) - 1] = 0;
  xSemaphoreGive(robotLock);
  if (apOn) { server.stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); apOn = false; }
  if (pass[0]) {  // no default password: the AP runs only after "wifi <password>" on the console
    uint64_t mac = ESP.getEfuseMac();
    char ssid[16];
    snprintf(ssid, sizeof(ssid), "LineMaze-%02X%02X", (unsigned)((mac >> 32) & 0xff), (unsigned)((mac >> 40) & 0xff));
    WiFi.mode(WIFI_AP);
    if (WiFi.softAP(ssid, pass)) {
      server.begin();
      apOn = true;
      Serial.printf("wifi access point %s, page http://192.168.4.1/\n", ssid);  // never the password
    }
  } else {
    Serial.println("wifi off (set a password with: wifi <password>)");
  }
  memset(pass, 0, sizeof(pass));
}

static void webTask(void*) {
  bool apOn = false;
  server.on("/", HTTP_GET, [] { server.send(200, "text/html", WEB_PAGE); });
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/cmd", HTTP_POST, handleCmd);
  server.on("/api/set", HTTP_POST, handleSet);
  server.onNotFound([] { server.send(404, "text/plain", "not found"); });
  for (;;) {
    if (apRestart) { apRestart = false; restartAp(apOn); }
    if (apOn) server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---- setup / loop (core 1) ----
void setup() {
  // Safe state first (spec section 2): driver disabled, PWM 0, all INx LOW, IR LEDs off.
  pinMode(PIN_STBY, OUTPUT); digitalWrite(PIN_STBY, LOW);
  const int outs[] = {PIN_AIN1, PIN_AIN2, PIN_BIN1, PIN_BIN2, PIN_PWMA, PIN_PWMB, PIN_LEDON};
  for (int p : outs) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  ledcAttach(PIN_PWMA, PWM_HZ, PWM_BITS); ledcWrite(PIN_PWMA, 0);
  ledcAttach(PIN_PWMB, PWM_HZ, PWM_BITS); ledcWrite(PIN_PWMB, 0);
  pinMode(PIN_START, INPUT_PULLUP);
  pinMode(PIN_MODE, INPUT_PULLUP);
  rgbLedWrite(PIN_RGB, 0, 0, 0);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  robotLock = xSemaphoreCreateMutex();
  robot.begin(millis());
  loadSettings();
  Serial.println("line-maze-robot ready, type help");

  xTaskCreatePinnedToCore(webTask, "web", 6144, nullptr, 1, nullptr, 0);

  // Task watchdog on the loop task: 1 s, panic = reset (the robot then boots stopped in IDLE).
  esp_task_wdt_config_t wdt = {.timeout_ms = 1000, .idle_core_mask = 0, .trigger_panic = true};
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(nullptr);
  nextUs = micros();
}

void loop() {
  uint32_t us = micros();
  if ((int32_t)(us - nextUs) < 0) return;
  nextUs += LOOP_MS * 1000u;
  if ((uint32_t)(us - nextUs) > 20000u) nextUs = us + LOOP_MS * 1000u;  // resync after a long stall

  lm::Inputs in;
  for (int i = 0; i < 8; i++) in.raw[i] = (uint16_t)analogReadMilliVolts(PIN_LINE[i]);
  in.vbatPinMv = (uint16_t)analogReadMilliVolts(PIN_VBAT);
  in.startPressed = digitalRead(PIN_START) == LOW;
  in.modePressed = digitalRead(PIN_MODE) == LOW;

  char reply[200] = "", event[200] = "";
  uint8_t bits;
  static lm::Calibration cal;
  static lm::Tuning tune;
  static char path[MAZE_PATH_MAX + 1], wifi[64];
  uint8_t mode = 0;

  xSemaphoreTake(robotLock, portMAX_DELAY);
  lm::Outputs o = robot.tick(millis(), in);
  while (Serial.available() > 0) {
    robot.feed((char)Serial.read());
    if (robot.reply()) {  // one reply per line; print it before the next line is parsed
      strncpy(reply, robot.reply(), sizeof(reply) - 1);
      robot.clearReply();
      xSemaphoreGive(robotLock);
      Serial.println(reply);
      reply[0] = 0;
      xSemaphoreTake(robotLock, portMAX_DELAY);
    }
  }
  if (robot.event()) { strncpy(event, robot.event(), sizeof(event) - 1); robot.clearEvent(); }
  bits = robot.takeSave();
  if (bits) {
    cal = robot.calibration(); tune = robot.tuning(); mode = (uint8_t)robot.mode();
    strncpy(path, robot.path(), sizeof(path) - 1);
    strncpy(wifi, robot.wifiPassword(), sizeof(wifi) - 1);
  }
  xSemaphoreGive(robotLock);

  writeOutputs(o);
  if (event[0]) Serial.println(event);
  if (bits) {
    saveSettings(bits, cal, tune, mode, path, wifi);
    memset(wifi, 0, sizeof(wifi));
    if (bits & lm::SAVE_WIFI) apRestart = true;
  }
  esp_task_wdt_reset();
}
