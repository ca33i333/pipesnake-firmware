// Quadrature encoder counter — see encoder.h
#include "encoder.h"

void Encoder::begin() {
  // Internal pull-ups suit open-collector Hall encoders (common on N20 motors).
  pinMode(pinA_, INPUT_PULLUP);
  pinMode(pinB_, INPUT_PULLUP);
  attachInterruptArg(digitalPinToInterrupt(pinA_), &Encoder::onEdge, this, CHANGE);
}

void IRAM_ATTR Encoder::onEdge(void* arg) {
  Encoder* self = static_cast<Encoder*>(arg);
  const bool a = digitalRead(self->pinA_);
  const bool b = digitalRead(self->pinB_);
  // A and B equal -> one direction, different -> the other.
  int32_t step = (a == b) ? 1 : -1;
  if (self->invert_) step = -step;
  self->count_ = self->count_ + step;
}
