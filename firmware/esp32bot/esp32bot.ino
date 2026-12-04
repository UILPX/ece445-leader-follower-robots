// Group55 v0.4 motor and odometry board. The forward camera joins Wi-Fi separately.
#include <Arduino.h>
#include <WiFi.h>

#include "drive.h"
#include "peripherals.h"
#include "wifi_credentials.h"

constexpr uint32_t wifiRetryMs = 15000;
constexpr uint32_t wifiReportMs = 2000;

void setup() {
  // Hold RUN and both PWM outputs low before initializing sensors or Wi-Fi.
  const bool motorsReady = setupMotorOutputs();
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  const bool encodersReady = setupPeripherals();
  startDriveSupervisor(motorsReady && encodersReady);

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setHostname("group55-bot");
  WiFi.onEvent(onDriveDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  startDriveServer();
}

void loop() {
  static uint32_t lastRetry = 0;
  static uint32_t lastReport = 0;
  const uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED && now - lastRetry >= wifiRetryMs) {
    lastRetry = now;
    WiFi.reconnect();
  }
  if (now - lastReport >= wifiReportMs) {
    lastReport = now;
    if (Serial.availableForWrite()>=96) Serial.printf("WIFI fw=convoy-wheel-1 state=%d ip=%s mac=%s\n", WiFi.status(),
                  WiFi.localIP().toString().c_str(), WiFi.macAddress().c_str());
  }

  handleDriveClient();
  pollPeripherals();
  delay(1);
}
