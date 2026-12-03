// =============================================================================
// Supervisor: turns operator commands + sensor readings into motor outputs.
// -----------------------------------------------------------------------------
// Plain C++ with no Arduino calls (unit-tested on a laptop, see test/host).
//
// State rules (details in docs/PROTOCOL.md):
//   IDLE  --RUN-->  RUN          RUN  --STOP--> IDLE (outputs ramp to 0)
//   any   --ESTOP-> ESTOP        ESTOP/FAULT --RESET--> IDLE (if cause is gone)
//   any   --fault-> FAULT        FAULT(timeout only) --STOP--> IDLE
// In ESTOP and FAULT the outputs drop to 0 at once (no ramp).
// =============================================================================
#pragma once

#include <stdint.h>

#include "protocol.h"

namespace ps {

struct Limits {
  uint32_t cmdTimeoutMs = 250;
  float slewPctPerS = 200.0f;

  bool encodersFitted = true;
  float stallMinDutyPct = 30.0f;
  uint32_t stallTimeMs = 500;

  bool currentFitted = false;
  uint16_t overcurrentMa = 1200;
  uint32_t overcurrentTimeMs = 100;

  bool vbusFitted = false;
  uint16_t lowVbusMv = 20000;
  uint32_t lowVbusTimeMs = 500;
};

struct Sensors {
  int32_t encMid = 0;
  int32_t encRear = 0;
  uint16_t iMidMa = 0;
  uint16_t iRearMa = 0;
  uint16_t vBusMv = 0;
};

class Supervisor {
 public:
  explicit Supervisor(const Limits& limits) : lim_(limits) {}

  // Call for every valid command line.
  void onCommand(const Command& cmd, uint32_t nowMs);

  // Call at a fixed rate (e.g. every 5 ms). Checks faults and ramps outputs.
  void update(uint32_t nowMs, const Sensors& s);

  float outputMid() const { return outMid_; }    // -100..100 %
  float outputRear() const { return outRear_; }  // -100..100 %
  State state() const { return state_; }
  uint8_t faults() const { return faults_; }
  // True when the drivers should be enabled at all (false in ESTOP / FAULT).
  bool driveEnabled() const { return state_ == State::Idle || state_ == State::Run; }

 private:
  struct Timer {  // "condition has been true since ..." helper
    bool on = false;
    uint32_t sinceMs = 0;
    bool heldFor(bool condition, uint32_t nowMs, uint32_t durationMs);
  };

  void raise(uint8_t bits);
  void hardStop();
  static float rampToward(float current, float target, float maxStep);

  Limits lim_;
  State state_ = State::Idle;
  uint8_t faults_ = FAULT_NONE;
  uint8_t activeConditions_ = FAULT_NONE;  // causes that are still present right now

  float targetMid_ = 0, targetRear_ = 0;
  float outMid_ = 0, outRear_ = 0;

  bool haveCommand_ = false;
  uint32_t lastCmdMs_ = 0;
  bool haveUpdate_ = false;
  uint32_t lastUpdateMs_ = 0;

  Timer ocMid_, ocRear_, lowV_;
  int32_t lastEncMid_ = 0, lastEncRear_ = 0;
  uint32_t lastMoveMid_ = 0, lastMoveRear_ = 0;
};

}  // namespace ps
