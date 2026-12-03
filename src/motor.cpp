// Motor driver channel — see motor.h
#include "motor.h"

void Motor::begin(uint32_t freqHz, uint8_t bits) {
  // Driver off before anything else, so the motor cannot twitch at boot.
  pinMode(enPin_, OUTPUT);
  digitalWrite(enPin_, LOW);
  pinMode(dirPin_, OUTPUT);
  digitalWrite(dirPin_, LOW);

  maxDuty_ = (1UL << bits) - 1;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pwmPin_, freqHz, bits);  // Arduino-ESP32 core 3.x API
#else
  ledcSetup(channel_, freqHz, bits);  // Arduino-ESP32 core 2.x API
  ledcAttachPin(pwmPin_, channel_);
#endif
  writeDuty(0);
}

void Motor::set(float percent, bool enable) {
  if (percent > 100.0f) percent = 100.0f;
  if (percent < -100.0f) percent = -100.0f;
  if (invert_) percent = -percent;

  if (!enable || percent == 0.0f) {
    writeDuty(0);
    digitalWrite(enPin_, enable ? HIGH : LOW);
    return;
  }

  const bool forward = percent > 0.0f;
  const float magnitude = forward ? percent : -percent;
  digitalWrite(dirPin_, forward ? HIGH : LOW);
  writeDuty(static_cast<uint32_t>(magnitude * maxDuty_ / 100.0f + 0.5f));
  digitalWrite(enPin_, HIGH);
}

void Motor::writeDuty(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwmPin_, duty);
#else
  ledcWrite(channel_, duty);
#endif
}
