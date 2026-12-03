// PipeSnake command / telemetry protocol — see protocol.h and docs/PROTOCOL.md
#include "protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace ps {

namespace {

constexpr size_t kMaxLine = 96;  // longest line we accept

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Parse a whole field as a signed integer. Rejects empty fields and junk.
bool parseInt(const char* field, long& value) {
  if (field == nullptr || *field == '\0') return false;
  char* end = nullptr;
  value = strtol(field, &end, 10);
  return end != field && *end == '\0';
}

bool parseMode(const char* field, Mode& mode) {
  if (strcmp(field, "RUN") == 0)   { mode = Mode::Run;   return true; }
  if (strcmp(field, "STOP") == 0)  { mode = Mode::Stop;  return true; }
  if (strcmp(field, "ESTOP") == 0) { mode = Mode::Estop; return true; }
  if (strcmp(field, "RESET") == 0) { mode = Mode::Reset; return true; }
  return false;
}

}  // namespace

uint8_t checksum(const char* s, size_t n) {
  uint8_t cs = 0;
  for (size_t i = 0; i < n; ++i) cs ^= static_cast<uint8_t>(s[i]);
  return cs;
}

ParseResult parseCommand(const char* line, Command& out) {
  if (line == nullptr || strncmp(line, "CMD,", 4) != 0) return ParseResult::NotCommand;

  // 1. Find "*CS" and check it (exactly 2 hex digits, nothing after)
  const char* star = strchr(line, '*');
  if (star == nullptr) return ParseResult::NoChecksum;
  const int hi = hexValue(star[1]);
  const int lo = (hi < 0) ? -1 : hexValue(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') return ParseResult::NoChecksum;

  const size_t bodyLen = static_cast<size_t>(star - line);
  if (bodyLen >= kMaxLine) return ParseResult::BadFormat;
  if (checksum(line, bodyLen) != static_cast<uint8_t>((hi << 4) | lo)) {
    return ParseResult::BadChecksum;
  }

  // 2. Copy the body (without "CMD,") so we can split it on commas
  char body[kMaxLine];
  memcpy(body, line + 4, bodyLen - 4);
  body[bodyLen - 4] = '\0';

  const char* fields[4];
  size_t count = 0;
  char* p = body;
  fields[count++] = p;
  while (*p != '\0') {
    if (*p == ',') {
      *p = '\0';
      if (count == 4) return ParseResult::BadFormat;  // too many fields
      fields[count++] = p + 1;
    }
    ++p;
  }
  if (count != 4) return ParseResult::BadFormat;

  // 3. Convert and range-check. Out-of-range speeds are rejected, not clamped,
  //    so a bug on the laptop side shows up instead of being hidden.
  long seq = 0, vMid = 0, vRear = 0;
  Mode mode = Mode::Stop;
  if (!parseInt(fields[0], seq) || !parseInt(fields[1], vMid) || !parseInt(fields[2], vRear)) {
    return ParseResult::BadFormat;
  }
  if (seq < 0) return ParseResult::BadValue;
  if (vMid < -100 || vMid > 100 || vRear < -100 || vRear > 100) return ParseResult::BadValue;
  if (!parseMode(fields[3], mode)) return ParseResult::BadValue;

  out.seq = static_cast<uint32_t>(seq);
  out.vMid = static_cast<int16_t>(vMid);
  out.vRear = static_cast<int16_t>(vRear);
  out.mode = mode;
  return ParseResult::Ok;
}

size_t formatTelemetry(const Telemetry& t, char* buf, size_t bufLen) {
  if (buf == nullptr || bufLen == 0) return 0;
  const int body = snprintf(buf, bufLen, "TLM,%lu,%lu,%ld,%ld,%u,%u,%u,%s,%02X",
                            static_cast<unsigned long>(t.seq), static_cast<unsigned long>(t.tMs),
                            static_cast<long>(t.encMid), static_cast<long>(t.encRear),
                            static_cast<unsigned>(t.iMidMa), static_cast<unsigned>(t.iRearMa),
                            static_cast<unsigned>(t.vBusMv), stateName(t.state),
                            static_cast<unsigned>(t.faults));
  if (body < 0 || static_cast<size_t>(body) + 5 > bufLen) {  // + "*CS\n" + '\0'
    buf[0] = '\0';
    return 0;
  }
  const uint8_t cs = checksum(buf, static_cast<size_t>(body));
  snprintf(buf + body, bufLen - body, "*%02X\n", cs);
  return static_cast<size_t>(body) + 4;
}

const char* stateName(State s) {
  switch (s) {
    case State::Idle:  return "IDLE";
    case State::Run:   return "RUN";
    case State::Estop: return "ESTOP";
    case State::Fault: return "FAULT";
  }
  return "?";
}

const char* modeName(Mode m) {
  switch (m) {
    case Mode::Run:   return "RUN";
    case Mode::Stop:  return "STOP";
    case Mode::Estop: return "ESTOP";
    case Mode::Reset: return "RESET";
  }
  return "?";
}

const char* parseResultName(ParseResult r) {
  switch (r) {
    case ParseResult::Ok:          return "OK";
    case ParseResult::NotCommand:  return "NOT_COMMAND";
    case ParseResult::NoChecksum:  return "NO_CHECKSUM";
    case ParseResult::BadChecksum: return "BAD_CHECKSUM";
    case ParseResult::BadFormat:   return "BAD_FORMAT";
    case ParseResult::BadValue:    return "BAD_VALUE";
  }
  return "?";
}

}  // namespace ps
