#pragma once

#include <WiFi.h>

bool setupMotorOutputs();
void startDriveSupervisor(bool hardwareReady);
void onDriveDisconnect(WiFiEvent_t event, WiFiEventInfo_t info);
void startDriveServer();
void handleDriveClient();
bool driveDisarmed();
void setFrontFeedback(bool qualified, uint16_t nearestMm, uint32_t nearestEchoMs);
