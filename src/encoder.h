// =============================================================================
// Quadrature encoder counter (interrupt on channel A, "x2" decoding) — IF-004
// -----------------------------------------------------------------------------
// Counts both edges of A and uses B for direction. Distance along the pipe
// (T-015): distance = counts / (counts per wheel turn) * pi * wheel diameter.
// =============================================================================
#pragma once

#include <Arduino.h>

class Encoder {
 public:
  Encoder(uint8_t pinA, uint8_t pinB, bool invert) : pinA_(pinA), pinB_(pinB), invert_(invert) {}

  void begin();
  int32_t count() const { return count_; }  // 32-bit read is atomic on ESP32

 private:
  static void IRAM_ATTR onEdge(void* arg);

  uint8_t pinA_, pinB_;
  bool invert_;
  volatile int32_t count_ = 0;
};
