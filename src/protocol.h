// =============================================================================
// PipeSnake command / telemetry protocol (T-005 draft, IF-018)
// -----------------------------------------------------------------------------
// Plain C++ with no Arduino calls, so it can be unit-tested on a laptop.
//
// One ASCII line per message, ended by '\n' ('\r' is ignored):
//   Command   (laptop -> robot, 20 Hz):
//     CMD,<seq>,<v_mid>,<v_rear>,<mode>*CS
//   Telemetry (robot -> laptop, 10 Hz):
//     TLM,<seq>,<t_ms>,<enc_mid>,<enc_rear>,<I_mid>,<I_rear>,<V_bus>,<state>,<fault>*CS
//
// CS = XOR of every character before '*', written as 2 hex digits
// (same idea as NMEA 0183). See docs/PROTOCOL.md for units and rules.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ps {

// Operator modes sent in a command
enum class Mode : uint8_t {
  Run,    // follow v_mid / v_rear
  Stop,   // controlled stop (also acknowledges a comms timeout)
  Estop,  // emergency stop, latched until Reset
  Reset   // clear latched e-stop / faults (proposed addition, see PROTOCOL.md)
};

// Robot supervisory states reported in telemetry
enum class State : uint8_t {
  Idle,   // motors off, ready
  Run,    // motors following commands
  Estop,  // latched emergency stop
  Fault   // motors off because of a fault (see fault bits)
};

// Fault bits (telemetry <fault> field, hex)
enum FaultBits : uint8_t {
  FAULT_NONE        = 0x00,
  FAULT_OVERCURRENT = 0x01,
  FAULT_LOW_VBUS    = 0x02,
  FAULT_CMD_TIMEOUT = 0x04,
  FAULT_ENC_STALL   = 0x08,
};

struct Command {
  uint32_t seq = 0;
  int16_t vMid = 0;   // % of full speed, -100..100 (+ = forward)
  int16_t vRear = 0;  // % of full speed, -100..100
  Mode mode = Mode::Stop;
};

struct Telemetry {
  uint32_t seq = 0;
  uint32_t tMs = 0;       // robot clock, ms since boot
  int32_t encMid = 0;     // encoder counts since boot (signed)
  int32_t encRear = 0;
  uint16_t iMidMa = 0;    // motor current, mA
  uint16_t iRearMa = 0;
  uint16_t vBusMv = 0;    // bus voltage, mV
  State state = State::Idle;
  uint8_t faults = FAULT_NONE;
};

enum class ParseResult : uint8_t {
  Ok,
  NotCommand,   // line does not start with "CMD,"
  NoChecksum,   // missing "*CS"
  BadChecksum,  // checksum does not match
  BadFormat,    // wrong number of fields / not a number
  BadValue      // speed out of range or unknown mode
};

// XOR checksum over n characters
uint8_t checksum(const char* s, size_t n);

// Parse one command line (without the trailing newline). `out` is only
// written when the result is Ok.
ParseResult parseCommand(const char* line, Command& out);

// Write one telemetry line including "*CS\n". Returns characters written
// (0 if the buffer is too small).
size_t formatTelemetry(const Telemetry& t, char* buf, size_t bufLen);

const char* stateName(State s);
const char* modeName(Mode m);
const char* parseResultName(ParseResult r);

}  // namespace ps
