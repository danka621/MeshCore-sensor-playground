#pragma once

#include <helpers/SensorManager.h>
#include <MyLD2410.h>

class MotionSensorManager : public SensorManager {
  MyLD2410 radar;
  bool _armed;
  bool _motionDetected;
  unsigned long _distanceCm;
  unsigned long _lastFrameMs;
public:
  MotionSensorManager();
  bool begin() override;
  bool querySensors(uint8_t requester_permissions, CayenneLPP& telemetry) override;
  void loop() override;
  bool configureForMaxRange();
  bool isMotionDetected() const { return _motionDetected; }
  bool isArmed() const { return _armed; }
  void setArmed(bool armed) { _armed = armed; }
  bool isRadarConnected() const { return _lastFrameMs > 0 && (millis() - _lastFrameMs) < 3000; }
};