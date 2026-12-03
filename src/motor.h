// =============================================================================
// Motor driver channel: PWM (speed) + DIR (direction) + EN (enable) — IF-009
// =============================================================================
#pragma once

#include <Arduino.h>

class Motor {
 public:
  Motor(uint8_t pwmPin, uint8_t dirPin, uint8_t enPin, uint8_t ledcChannel, bool invert)
      : pwmPin_(pwmPin), dirPin_(dirPin), enPin_(enPin), channel_(ledcChannel), invert_(invert) {}

  void begin(uint32_t freqHz, uint8_t bits);

  // percent: -100..100 (+ = forward). enable=false disables the driver output.
  void set(float percent, bool enable);

 private:
  void writeDuty(uint32_t duty);

  uint8_t pwmPin_, dirPin_, enPin_, channel_;
  bool invert_;
  uint32_t maxDuty_ = 1023;
};
