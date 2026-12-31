#include "MotionSensorManager.h"

#define RADAR_RX_PIN 39  // Connect to LD2410C TX
#define RADAR_TX_PIN 40  // Connect to LD2410C RX

MotionSensorManager::MotionSensorManager() : radar(Serial1) {
  _armed = true;  // armed at boot up
  _motionDetected = false;
  _distanceCm = 0;
  _lastFrameMs = 0;
}

bool MotionSensorManager::begin() {
  Serial1.setRxBufferSize(1024);
  Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(200);
  while (Serial1.available()) Serial1.read();
  bool ok = radar.begin();
  if (ok) _lastFrameMs = millis();
  return ok;
}

bool MotionSensorManager::querySensors(uint8_t requester_permissions, CayenneLPP& telemetry) {
  telemetry.addSwitch(TELEM_CHANNEL_SELF, _armed ? 1 : 0);
  telemetry.addPresence(TELEM_CHANNEL_SELF, _motionDetected ? 1 : 0);
  telemetry.addDistance(TELEM_CHANNEL_SELF, ((float)_distanceCm) / 100.0f);  // convert to meters
  return true;
}

void MotionSensorManager::loop() {
  if (radar.check() == MyLD2410::Response::DATA) {
    _lastFrameMs = millis();
    _motionDetected = radar.presenceDetected();
    _distanceCm = _motionDetected ? radar.detectedDistance() : 0;
  } else if (!isRadarConnected()) {
    _motionDetected = false;
    _distanceCm = 0;
  }
}

bool MotionSensorManager::configureForMaxRange() {
  Serial1.end();
  delay(50);
  Serial1.begin(256000, SERIAL_8N1, RADAR_RX_PIN, RADAR_TX_PIN);
  delay(100);
  while (Serial1.available()) Serial1.read();
  return radar.setMaxGate(8, 8, 15);
}
