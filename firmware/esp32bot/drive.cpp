#include <Arduino.h>
#include <Preferences.h>
#include <WebServer.h>
#include <esp_timer.h>

#include "controls.h"
#include "drive.h"
#include "peripherals.h"
#include "wheel_loop.h"

namespace {
constexpr int runPin = 1;
constexpr int batterySensePin = 4;
constexpr int pwmPins[] = {18, 47};     // left, right
constexpr int dirPins[] = {21, 7};
constexpr int faultPins[] = {38, 48};   // active low
constexpr int pwmFrequencyHz = 20000;
constexpr int pwmResolutionBits = 8;
constexpr uint32_t maxDuty = 255;       // out of 255
constexpr int batteryDividerRatio = 5;
constexpr int minBatteryMv = 6300;
constexpr uint32_t commandTimeoutMs = 450;
constexpr uint32_t driverSettleMs = 12;
constexpr uint32_t dutyRampMs = 80;

enum Motion { Stopped, Forward, Reverse, Left, Right, ForwardLeft, ForwardRight, ReverseLeft, ReverseRight };
constexpr const char *motionNames[] = {"stopped", "forward", "reverse", "left", "right",
                                       "forward left", "forward right", "reverse left", "reverse right"};

WebServer http(80);
SemaphoreHandle_t driveMutex;
volatile uint32_t faultEdges[2] = {};  // Each aligned word has a single ISR writer.
uint32_t edgesAtEnable[2] = {};
bool driveAvailable = false;
char bootId[17] = {};
uint32_t session = 0;                  // zero means disarmed
uint32_t commandDeadline = 0;
uint32_t motionStartedAt = 0;
Motion motion = Stopped;
int wheelTarget[2] = {};  // Signed percent of the existing PWM cap.
int batteryMv = 0;
const char *lastStop = "startup";
uint32_t safetySeq = 0;
uint32_t operatorStopSeq = 0;
Preferences stopMemory;
const char *safetyReason = "none";
uint8_t lastFaultMask = 0;
WheelLoop wheelLoop;
int64_t sampledCounts[2] = {};
bool countsValid = false;
uint8_t encoderReadMask = 0;
char encoderFault[448] = "null";
int64_t countsAtMs = 0;
bool frontGuard=false, frontQualified=false;
uint16_t nearestRange=0;
uint32_t nearestEcho=0;

void IRAM_ATTR onLeftFault() { ++faultEdges[0]; }
void IRAM_ATTR onRightFault() { ++faultEdges[1]; }

uint8_t liveFaultMask() {
  return (!digitalRead(faultPins[0]) ? 1 : 0) | (!digitalRead(faultPins[1]) ? 2 : 0);
}

// Called with driveMutex held. A zero wheel request may retain the session.
void idleWheels() {
  digitalWrite(runPin, LOW);
  ledcWrite(pwmPins[0], 0);
  ledcWrite(pwmPins[1], 0);
  wheelTarget[0] = wheelTarget[1] = 0;
  motion = Stopped;
}

void halt(const char *reason, bool safetyTrip = false) {
  wheelLoop.mode=WheelLoop::Off;
  frontGuard=false;
  idleWheels();
  session = 0;
  lastStop = reason;
  if (safetyTrip) {
    ++safetySeq;
    safetyReason = reason;
  }
}

const char *encoderReadError() {
  if (encoderReadMask==1) return "right encoder read failed";
  if (encoderReadMask==2) return "left encoder read failed";
  return "both encoder reads failed";
}

void haltEncoder(const char *reason) {
  const uint32_t now=millis();
  const char *modes[]={"off","sync","position","done"};
  const bool tracking=wheelLoop.mode!=WheelLoop::Off;
  int64_t progress[2]={};
  for (int i=0;i<2 && tracking;++i)
    progress[i]=wheelLoop.direction[i]*(i ? -1 : 1)*(sampledCounts[i]-wheelLoop.origin[i]);
  snprintf(encoderFault,sizeof(encoderFault),
           "{\"seq\":%lu,\"at_ms\":%lu,\"reason\":\"%s\",\"read_mask\":%u,\"mode\":\"%s\","
           "\"duty\":[%d,%d],\"counts\":[%lld,%lld],\"progress\":[%lld,%lld],"
           "\"cps\":[%d,%d],\"no_progress_ms\":[%lu,%lu]}",
           (unsigned long)(safetySeq+1),(unsigned long)now,reason,(unsigned)encoderReadMask,modes[wheelLoop.mode],
           wheelTarget[0],wheelTarget[1],(long long)sampledCounts[0],(long long)sampledCounts[1],
           (long long)progress[0],(long long)progress[1],(int)wheelLoop.rate[0],(int)wheelLoop.rate[1],
           (unsigned long)(tracking ? now-wheelLoop.lastProgress[0] : 0),(unsigned long)(tracking ? now-wheelLoop.lastProgress[1] : 0));
  halt(reason,true);
}

bool commandExpired() {
  return static_cast<int32_t>(millis() - commandDeadline) >= 0;
}

// Check protection before accepting a renewal. A short fault pulse remains
// attributable to each side after the active-low fault inputs return high.
void checkSession() {
  if (!session) return;
  uint8_t faults = liveFaultMask();
  if (motion != Stopped) {
    if (faultEdges[0] != edgesAtEnable[0]) faults |= 1;
    if (faultEdges[1] != edgesAtEnable[1]) faults |= 2;
  }
  if (faults) {
    lastFaultMask = faults;
    halt("driver fault", true);
  } else if (batteryMv < minBatteryMv) {
    halt("low battery", true);
  } else if (WiFi.status() != WL_CONNECTED) {
    halt("Wi-Fi disconnected");
  } else if (commandExpired()) {
    halt("command timeout");
  }
}

// The supervisor runs independently of web requests and sensor I/O.
void superviseDrive(void *) {
  for (;;) {
    const int sampleMv = batteryDividerRatio * static_cast<int>(analogReadMilliVolts(batterySensePin));
    xSemaphoreTake(driveMutex, portMAX_DELAY);
    batteryMv = sampleMv;
    checkSession();
    encoderReadMask=readEncoder(0,sampledCounts[0]) ? 1 : 0;
    if (readEncoder(1,sampledCounts[1])) encoderReadMask|=2;
    countsValid=encoderReadMask==3;
    countsAtMs=esp_timer_get_time()/1000;
    if (countsValid) wheelLoop.sample(sampledCounts,millis());
    if (session && frontGuard && motion!=Stopped) {
      uint32_t age=millis()-nearestEcho;
      float mmPerSec=fmaxf(60.f,(wheelLoop.rate[0]+wheelLoop.rate[1])*.5f*.05389f);
      if (!countsValid) haltEncoder(encoderReadError());
      else if (frontQualified && age<=250 && nearestRange<=18.35f+20.f+mmPerSec*(.065f+age*.001f)) halt("front obstacle",true);
    }
    int duty[2]={wheelTarget[0],wheelTarget[1]};
    if (session && wheelLoop.mode!=WheelLoop::Off) {
      const char *fault=countsValid ? wheelLoop.update(sampledCounts,millis(),duty) : encoderReadError();
      if (fault) haltEncoder(fault);
      else if (wheelLoop.mode==WheelLoop::Done && motion!=Stopped)
        idleWheels();
    }
    if (session && motion != Stopped) {
        const uint32_t elapsed = millis() - motionStartedAt;
        const uint32_t ramp = elapsed < driverSettleMs ? 0 : min(elapsed - driverSettleMs, dutyRampMs);
        const uint32_t cap = ramp * maxDuty / dutyRampMs;
        const uint32_t left = cap * abs(duty[0]) / 100;
        const uint32_t right = cap * abs(duty[1]) / 100;
        if (!ledcWrite(pwmPins[0], left) || !ledcWrite(pwmPins[1], right)) {
          halt("PWM fault", true);
          driveAvailable = false;
        }
    }
    xSemaphoreGive(driveMutex);
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

bool isControlRequest() {
  if (http.header("X-Car-Control") == "1") return true;
  http.send(403, "text/plain", "Use the car control page.");
  return false;
}

// The endpoints share the eight-digit hexadecimal token for the current press.
void formatToken(char (&buffer)[9]) {
  snprintf(buffer, sizeof(buffer), "%08lx", static_cast<unsigned long>(session));
}

void handleArm() {
  if (!isControlRequest()) return;
  // Clients resuming after a disconnection may bind this request to the
  // boot and safety state they just observed. Browser arms remain supported.
  const bool guarded = http.hasArg("boot_id") || http.hasArg("safety_seq");
  const String expectedBoot = http.arg("boot_id");
  const String expectedSafety = http.arg("safety_seq");
  char token[9] = {};
  xSemaphoreTake(driveMutex, portMAX_DELAY);
  checkSession();
  const char *denial = nullptr;
  if (guarded && (expectedBoot != bootId || expectedSafety != String(safetySeq))) denial = "boot or safety state changed";
  else if (!driveAvailable) denial = "drive hardware unavailable";
  else if (liveFaultMask()) denial = "driver fault active";
  else if (batteryMv < minBatteryMv) denial = "low battery";
  else if (WiFi.status() != WL_CONNECTED) denial = "Wi-Fi disconnected";
  else if (session) denial = "session busy";
  if (!denial) {
    do {
      session = esp_random();
    } while (!session);
    formatToken(token);
    commandDeadline = millis() + commandTimeoutMs;
  }
  xSemaphoreGive(driveMutex);
  http.send(denial ? 409 : 200, "text/plain", denial ? denial : token);
}

bool readAxis(const char *name, int &axis) {
  const String value = http.arg(name);
  if (value.isEmpty() || value.length() > 4) return false;
  unsigned int i = value[0] == '-' ? 1 : 0;
  if (i == value.length()) return false;
  for (; i < value.length(); ++i) {
    if (value[i] < '0' || value[i] > '9') return false;
  }
  axis = value.toInt();
  return axis >= -100 && axis <= 100;
}

Motion stickMotion(int x, int y) {
  if (y > 0) return x < 0 ? ForwardLeft : x > 0 ? ForwardRight : Forward;
  if (y < 0) return x < 0 ? ReverseLeft : x > 0 ? ReverseRight : Reverse;
  return x < 0 ? Left : x > 0 ? Right : Stopped;
}

void applyWheels(int left, int right, Motion requested) {
  if (requested == Stopped) {
    if (motion != Stopped) idleWheels();
    return;
  }

  const int mix[] = {left, right};
  bool restart = motion == Stopped;
  for (int i = 0; i < 2; ++i) {
    if (mix[i] && (mix[i] < 0) != digitalRead(dirPins[i])) restart = true;
  }
  if (restart) {
    // Disable the bridge and zero both duties before changing a DIR pin.
    idleWheels();
    for (int i = 0; i < 2; ++i) {
      if (mix[i]) digitalWrite(dirPins[i], mix[i] < 0);
    }
    digitalWrite(runPin, HIGH);
    delayMicroseconds(1000);
    // Baseline after the existing 1 ms zero-duty bridge settle. A fault pin
    // held low still trips the supervisor; pulse counts latch subsequent edges.
    edgesAtEnable[0] = faultEdges[0];
    edgesAtEnable[1] = faultEdges[1];
    motionStartedAt = millis();
  }
  for (int i = 0; i < 2; ++i) wheelTarget[i] = mix[i];
  motion = requested;
}

void sendStatus(bool full);

void handleDrive() {
  if (!isControlRequest()) return;
  int x = 0, y = 0, left = 0, right = 0;
  const bool analog = http.hasArg("x") || http.hasArg("y");
  const bool wheels = http.hasArg("left") || http.hasArg("right");
  const bool feedback = http.hasArg("feedback");
  const bool sync = http.hasArg("wheel_sync");
  const bool bounded = http.hasArg("end_l") || http.hasArg("end_r");
  const bool guardRequested=http.hasArg("front_guard");
  if (guardRequested && http.arg("front_guard")!="1") { http.send(400,"text/plain","Invalid front guard"); return; }
  int64_t targets[2]={};
  if (bounded) {
    for (int i=0;i<2;++i) {
      const String arg=http.arg(i ? "end_r" : "end_l");
      // A 15-digit bound leaves ample signed headroom for subtracting counts.
      unsigned int digits=arg.startsWith("-") ? 1 : 0;
      if (digits==arg.length() || arg.length()-digits>15) { http.send(400,"text/plain","Invalid encoder target"); return; }
      for (unsigned int j=digits;j<arg.length();++j)
        if (arg[j]<'0' || arg[j]>'9') { http.send(400,"text/plain","Invalid encoder target"); return; }
      targets[i]=strtoll(arg.c_str(),nullptr,10);
    }
  }
  if (feedback && http.arg("feedback") != "1") {
    http.send(400, "text/plain", "Expected feedback=1 or omit the field");
    return;
  }
  if (wheels) {
    if (analog || http.hasArg("direction") || !readAxis("left", left) || !readAxis("right", right)) {
      http.send(400, "text/plain", "Expected left and right integer wheel percentages from -100 to 100");
      return;
    }
    x = left - right;
    y = left + right;
  } else if (analog) {
    if (!readAxis("x", x) || !readAxis("y", y) || http.hasArg("direction")) {
      http.send(400, "text/plain", "Expected integer x and y from -100 to 100");
      return;
    }
  } else {
    const String direction = http.arg("direction");
    if (direction == "forward") y = 100;
    else if (direction == "reverse") y = -100;
    else if (direction == "left") x = -100;
    else if (direction == "right") x = 100;
    else {
      http.send(400, "text/plain", "Unknown direction");
      return;
    }
  }
  if (!wheels) {
    const int scale = max(100, max(abs(y + x), abs(y - x)));
    left = 100 * (y + x) / scale;
    right = 100 * (y - x) / scale;
  }
  const Motion requested = stickMotion(x, y);
  if ((bounded && (!sync || abs(left)!=30)) || (sync && (http.arg("wheel_sync")!="1" || !wheels ||
       abs(left)<30 || abs(left)>60 || abs(right)!=abs(left)))) {
    http.send(400,"text/plain","Use equal wheel magnitudes 30..60, or 30 for position mode"); return;
  }
  const String suppliedToken = http.arg("token");
  char token[9];
  xSemaphoreTake(driveMutex, portMAX_DELAY);
  checkSession();
  formatToken(token);
  const char *denial = nullptr;
  if (!session) denial = lastStop;
  else if (suppliedToken != token) denial = "different drive session";
  else if (sync && !countsValid) { denial=encoderReadError(); haltEncoder(denial); }
  else if (sync && esp_timer_get_time()/1000-countsAtMs>60) { denial="encoder sample stale"; haltEncoder(denial); }
  else if (!analog && !wheels && motion != Stopped && motion != requested) denial = "release to change direction";
  const bool existingGoal=wheelLoop.mode==WheelLoop::Position || wheelLoop.mode==WheelLoop::Done;
  if (!denial && existingGoal && requested!=Stopped &&
      (!bounded || targets[0]!=wheelLoop.goal[0] || targets[1]!=wheelLoop.goal[1]
       || (left>0)!=(wheelLoop.direction[0]>0) || (right>0)!=(wheelLoop.direction[1]>0)))
    denial="stop before changing encoder target";
  if (!denial && bounded && !existingGoal) {
    int64_t remaining[2];
    for (int i=0;i<2;++i) {
      const int sign=((i ? right : left)>0 ? 1 : -1)*(i ? -1 : 1);
      remaining[i]=sign*(targets[i]-sampledCounts[i]);
      if (remaining[i]<=0 || remaining[i]>20000) denial="encoder target outside travel window";
    }
    if (llabs(remaining[0]-remaining[1])>160) denial="expected matched wheel travel";
  }
  if (!denial) {
    frontGuard=guardRequested && left+right>0;
    if (frontGuard && (!countsValid || (frontQualified && millis()-nearestEcho<=250 && nearestRange<=42))) {
      if (countsValid) halt("front obstacle",true);
      else haltEncoder(encoderReadError());
      xSemaphoreGive(driveMutex);
      if (feedback) sendStatus(false); else http.send(409,"text/plain","Front brake");
      return;
    }
    const bool changesDir=(left && (left<0)!=digitalRead(dirPins[0])) ||
                          (right && (right<0)!=digitalRead(dirPins[1]));
    if (requested!=Stopped && wheelLoop.needsCoast(left,right,changesDir,motion==Stopped)) {
      wheelLoop.mode=WheelLoop::Off;
      idleWheels();
      commandDeadline=millis()+commandTimeoutMs;
      xSemaphoreGive(driveMutex);
      if (feedback) sendStatus(false); else http.send(200,"text/plain","Coasting");
      return;
    }
    if (!sync) wheelLoop.mode=WheelLoop::Off;
    else if (!existingGoal && (bounded || wheelLoop.mode==WheelLoop::Off ||
                 (left>0)!=(wheelLoop.direction[0]>0) || (right>0)!=(wheelLoop.direction[1]>0)))
      wheelLoop.begin(left,right,sampledCounts,bounded ? targets : nullptr,millis());
    if (wheelLoop.mode!=WheelLoop::Done) applyWheels(left, right, requested);
    commandDeadline = millis() + commandTimeoutMs;
  }
  xSemaphoreGive(driveMutex);
  if (denial) http.send(409, "text/plain", denial);
  else if (feedback) sendStatus(false);
  else http.send(200, "text/plain", "OK");
}

void handleStop() {
  if (!isControlRequest()) return;
  const bool operatorStop = !http.hasArg("token");
  xSemaphoreTake(driveMutex, portMAX_DELAY);
  checkSession();
  char token[9];
  formatToken(token);
  if (operatorStop) {
    ++operatorStopSeq;
    halt("operator stop", true);
  } else if (session && http.arg("token") == token) {
    halt("stop command");
  }
  xSemaphoreGive(driveMutex);
  // Only an explicit web Stop advances the counter. The HTTP loop is its only
  // writer. Stop the bridge first and keep the watchdog independent of flash I/O.
  if (operatorStop && stopMemory.putUInt("web-stop", operatorStopSeq) != sizeof(operatorStopSeq)) {
    xSemaphoreTake(driveMutex, portMAX_DELAY);
    driveAvailable = false;
    xSemaphoreGive(driveMutex);
    http.send(503, "text/plain", "Stopped; could not save operator stop to flash");
    return;
  }
  http.send(200, "text/plain", "Stopped");
}

void sendStatus(bool full) {
  char encoderText[2][24] = {"null", "null"};
  char base[1408];
  xSemaphoreTake(driveMutex, portMAX_DELAY);
  if (countsValid) for (int i=0;i<2;++i)
    snprintf(encoderText[i],sizeof(encoderText[i]),"%lld",(long long)sampledCounts[i]);
  const char *states[]={"off","sync","position","done"};
  snprintf(base, sizeof(base),
           "{\"api\":2,\"boot_id\":\"%s\",\"uptime_ms\":%lld,\"encoders\":[%s,%s],"
           "\"motion\":\"%s\",\"run\":%d,\"pwm\":[%lu,%lu],\"armed\":%s,\"drive_available\":%s,"
           "\"battery_mv\":%d,\"last_stop\":\"%s\",\"driver_ok\":%s,\"last_fault_mask\":%u,"
           "\"safety_seq\":%lu,\"safety_reason\":\"%s\",\"operator_stop_seq\":%lu,"
           "\"encoder_fault\":%s,\"wheel_loop\":1,\"front_echo_guard\":1,\"wheel_mode\":\"%s\",\"wheel_cps\":[%d,%d]",
           bootId, (long long)countsAtMs, encoderText[0], encoderText[1],
           motionNames[motion], digitalRead(runPin),
           static_cast<unsigned long>(ledcRead(pwmPins[0])),
           static_cast<unsigned long>(ledcRead(pwmPins[1])),
           session ? "true" : "false", driveAvailable ? "true" : "false",
           batteryMv, lastStop, liveFaultMask() ? "false" : "true", (unsigned)lastFaultMask,
           (unsigned long)safetySeq, safetyReason, (unsigned long)operatorStopSeq,
           encoderFault,states[wheelLoop.mode],(int)wheelLoop.rate[0],(int)wheelLoop.rate[1]);
  xSemaphoreGive(driveMutex);
  String json;
  if (!json.reserve(full ? 2816 : 1024)) {
    http.send(503, "text/plain", "Status temporarily unavailable");
    return;
  }
  json = base;
  if (full) {
    json += ",\"mac\":\"";
    json += WiFi.macAddress();
    json += '"';
  }
  appendSensorStatus(json, full);
  json += '}';
  http.sendHeader("Cache-Control", "no-store");
  http.send(200, "application/json", json);
}
}  // namespace

bool driveDisarmed() {
  xSemaphoreTake(driveMutex,portMAX_DELAY);
  const bool off=session==0;
  xSemaphoreGive(driveMutex);
  return off;
}

void setFrontFeedback(bool qualified, uint16_t nearestMm, uint32_t nearestEchoMs) {
  xSemaphoreTake(driveMutex,portMAX_DELAY);
  frontQualified=qualified;
  nearestRange=nearestMm;
  nearestEcho=nearestEchoMs;
  xSemaphoreGive(driveMutex);
}

bool setupMotorOutputs() {
  for (int pin : {runPin, pwmPins[0], pwmPins[1], dirPins[0], dirPins[1]}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  bool ready = true;
  for (int side = 0; side < 2; ++side) {
    pinMode(faultPins[side], INPUT);
    attachInterrupt(faultPins[side], side == 0 ? onLeftFault : onRightFault, FALLING);
    if (!ledcAttach(pwmPins[side], pwmFrequencyHz, pwmResolutionBits) ||
        !ledcWrite(pwmPins[side], 0)) ready = false;
  }
  return ready;
}

void startDriveSupervisor(bool hardwareReady) {
  driveMutex = xSemaphoreCreateMutex();
  if (!driveMutex) {
    Serial.println("Drive startup stopped: could not allocate the motor mutex.");
    for (;;) delay(1000);
  }
  bool stopMemoryReady = stopMemory.begin("drive-station", false);
  if (stopMemoryReady) {
    operatorStopSeq = stopMemory.getUInt("web-stop", 0);
  } else {
    Serial.println("Drive unavailable: operator-stop storage unavailable.");
  }
  driveAvailable = hardwareReady && stopMemoryReady;
  if (xTaskCreate(superviseDrive, "drive-watch", 4096, nullptr, 4, nullptr) != pdPASS) {
    driveAvailable = false;
  }
}

void onDriveDisconnect(WiFiEvent_t, WiFiEventInfo_t) {
  xSemaphoreTake(driveMutex, portMAX_DELAY);
  checkSession();
  if (session) halt("Wi-Fi disconnected");
  xSemaphoreGive(driveMutex);
}

void startDriveServer() {
  snprintf(bootId, sizeof(bootId), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
  const char *headers[] = {"X-Car-Control"};
  http.collectHeaders(headers, 1);
  http.on("/", HTTP_GET, []() { http.send_P(200, "text/html; charset=utf-8", controlPage); });
  http.on("/status", HTTP_GET, []() { sendStatus(true); });
  http.on("/uwb/query", HTTP_POST, []() {
    if (!driveDisarmed() || !startUwbDiagnosis()) {
      http.send(409, "text/plain", "Vehicle armed or query already in progress");
      return;
    }
    http.send(202, "text/plain", "Read results from /status");
  });
  http.on("/odom", HTTP_GET, []() { sendStatus(false); });
  http.on("/arm", HTTP_POST, handleArm);
  http.on("/drive", HTTP_POST, handleDrive);
  http.on("/stop", HTTP_POST, handleStop);
  http.begin();
}

void handleDriveClient() {
  http.handleClient();
}
