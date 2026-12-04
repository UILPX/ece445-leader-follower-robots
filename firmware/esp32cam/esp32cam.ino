// Forward-facing AI Thinker ESP32-CAM. All navigation runs on the PC.
#include <Arduino.h>
#include <WiFi.h>
#include "camera_server.h"
#include "wifi_credentials.h"

void setup() {
  Serial.begin(115200);
  initializeVideo();
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("group55-camera");
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) { invalidateStream(); },
               ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void loop() {
  static uint32_t lastRetry = 0;
  static IPAddress previousAddress;
  const uint32_t now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    const IPAddress address = WiFi.localIP();
    if (address != previousAddress) {
      Serial.printf("Camera http://%s/  MJPEG http://%s:81/stream\n",
                    address.toString().c_str(), address.toString().c_str());
      previousAddress = address;
    }
    serviceVideo();
  } else {
    previousAddress = IPAddress();
    if (now - lastRetry >= 15000) {
      lastRetry = now;
      WiFi.reconnect();
    }
  }
  delay(5);
}
