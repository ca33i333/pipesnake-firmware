// Supervisor state machine — see supervisor.h
#include "supervisor.h"

namespace ps {

namespace {
inline float absf(float x) { return x < 0 ? -x : x; }
}  // namespace

bool Supervisor::Timer::heldFor(bool condition, uint32_t nowMs, uint32_t durationMs) {
  if (!condition) {
    on = false;
    return false;
  }
  if (!on) {
    on = true;
    sinceMs = nowMs;
  }
  return (nowMs - sinceMs) >= durationMs;  // unsigned maths survives millis() wrap
}

void Supervisor::onCommand(const Command& cmd, uint32_t nowMs) {
  haveCommand_ = true;
  lastCmdMs_ = nowMs;

  switch (cmd.mode) {
    case Mode::Estop:
      // E-stop always wins, from any state.
      state_ = State::Estop;
      hardStop();
      break;

    case Mode::Reset:
      if (state_ == State::Estop || state_ == State::Fault) {
        // Clear faults whose cause has gone. A comms timeout is gone because
        // a command just arrived.
        faults_ &= activeConditions_;
        faults_ &= static_cast<uint8_t>(~FAULT_CMD_TIMEOUT);
        state_ = (faults_ == FAULT_NONE) ? State::Idle : State::Fault;
        hardStop();
      } else {
        targetMid_ = targetRear_ = 0;  // RESET while running acts like STOP
        state_ = State::Idle;
      }
      break;

    case Mode::Stop:
      if (state_ == State::Fault && faults_ == FAULT_CMD_TIMEOUT) {
        // Operator acknowledged the comms loss -> ready again.
        faults_ = FAULT_NONE;
        state_ = State::Idle;
      } else if (state_ == State::Run) {
        state_ = State::Idle;  // outputs ramp down to 0 in update()
      }
      targetMid_ = targetRear_ = 0;
      break;

    case Mode::Run:
      // RUN is ignored in ESTOP / FAULT: the operator must RESET or STOP first,
      // so the robot never jumps back into motion by itself.
      if (state_ == State::Idle || state_ == State::Run) {
        state_ = State::Run;
        targetMid_ = cmd.vMid;
        targetRear_ = cmd.vRear;
      }
      break;
  }
}

void Supervisor::update(uint32_t nowMs, const Sensors& s) {
  const uint32_t dtMs = haveUpdate_ ? (nowMs - lastUpdateMs_) : 0;
  haveUpdate_ = true;
  lastUpdateMs_ = nowMs;

  // 1. Command timeout (comms loss). Only after the first command, so the
  //    robot does not show a fault while waiting for the laptop at boot.
  if (haveCommand_ && state_ != State::Estop && (nowMs - lastCmdMs_) > lim_.cmdTimeoutMs &&
      !(faults_ & FAULT_CMD_TIMEOUT)) {
    raise(FAULT_CMD_TIMEOUT);
  }

  // 2. Over-current and low bus voltage (must last a short time to count).
  activeConditions_ = FAULT_NONE;
  if (lim_.currentFitted) {
    const bool midHigh = s.iMidMa > lim_.overcurrentMa;
    const bool rearHigh = s.iRearMa > lim_.overcurrentMa;
    if (midHigh || rearHigh) activeConditions_ |= FAULT_OVERCURRENT;
    const bool tripMid = ocMid_.heldFor(midHigh, nowMs, lim_.overcurrentTimeMs);
    const bool tripRear = ocRear_.heldFor(rearHigh, nowMs, lim_.overcurrentTimeMs);
    if (tripMid || tripRear) raise(FAULT_OVERCURRENT);
  }
  if (lim_.vbusFitted) {
    const bool low = s.vBusMv < lim_.lowVbusMv;
    if (low) activeConditions_ |= FAULT_LOW_VBUS;
    if (lowV_.heldFor(low, nowMs, lim_.lowVbusTimeMs)) raise(FAULT_LOW_VBUS);
  }

  // 3. Encoder stall: driving hard but the wheel is not turning.
  if (lim_.encodersFitted) {
    if (s.encMid != lastEncMid_ || absf(outMid_) < lim_.stallMinDutyPct || state_ != State::Run) {
      lastMoveMid_ = nowMs;
    }
    if (s.encRear != lastEncRear_ || absf(outRear_) < lim_.stallMinDutyPct || state_ != State::Run) {
      lastMoveRear_ = nowMs;
    }
    lastEncMid_ = s.encMid;
    lastEncRear_ = s.encRear;
    if ((nowMs - lastMoveMid_) >= lim_.stallTimeMs || (nowMs - lastMoveRear_) >= lim_.stallTimeMs) {
      raise(FAULT_ENC_STALL);
    }
  }

  // 4. Outputs
  if (driveEnabled()) {
    const float step = lim_.slewPctPerS * static_cast<float>(dtMs) / 1000.0f;
    const float tMid = (state_ == State::Run) ? targetMid_ : 0.0f;
    const float tRear = (state_ == State::Run) ? targetRear_ : 0.0f;
    outMid_ = rampToward(outMid_, tMid, step);
    outRear_ = rampToward(outRear_, tRear, step);
  } else {
    hardStop();
  }
}

void Supervisor::raise(uint8_t bits) {
  faults_ |= bits;
  if (state_ != State::Estop) state_ = State::Fault;  // e-stop stays e-stop
  hardStop();
}

void Supervisor::hardStop() {
  targetMid_ = targetRear_ = 0;
  outMid_ = outRear_ = 0;
}

float Supervisor::rampToward(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

}  // namespace ps
