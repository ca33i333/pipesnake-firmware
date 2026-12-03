// Host unit tests for the protocol parser and the supervisor (no ESP32 needed).
// Build + run (one line):
//   g++ -std=c++17 -Wall -Iinclude -Isrc test/host/test_main.cpp src/protocol.cpp
//       src/supervisor.cpp -o build_test && ./build_test
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "protocol.h"
#include "supervisor.h"

using namespace ps;

static int failures = 0;
#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);           \
      ++failures;                                                      \
    }                                                                  \
  } while (0)

// ------------------------------------------------------------- protocol --
static void testParser() {
  Command c;
  // Checksums below were produced by host/ps_protocol.py -> cross-checks both sides.
  CHECK(parseCommand("CMD,1,50,50,RUN*32", c) == ParseResult::Ok);
  CHECK(c.seq == 1 && c.vMid == 50 && c.vRear == 50 && c.mode == Mode::Run);
  CHECK(parseCommand("CMD,7,-30,-30,RUN*34", c) == ParseResult::Ok);
  CHECK(c.vMid == -30 && c.vRear == -30);
  CHECK(parseCommand("CMD,2,0,0,STOP*60", c) == ParseResult::Ok && c.mode == Mode::Stop);
  CHECK(parseCommand("CMD,3,0,0,ESTOP*24", c) == ParseResult::Ok && c.mode == Mode::Estop);
  CHECK(parseCommand("cmd,1,50,50,RUN*32", c) == ParseResult::NotCommand);

  CHECK(parseCommand("CMD,1,50,50,RUN*33", c) == ParseResult::BadChecksum);
  CHECK(parseCommand("CMD,1,50,50,RUN", c) == ParseResult::NoChecksum);
  CHECK(parseCommand("CMD,1,50,50,RUN*3", c) == ParseResult::NoChecksum);
  CHECK(parseCommand("CMD,1,50,50,RUN*32x", c) == ParseResult::NoChecksum);
  CHECK(parseCommand("TLM,1,2,3*00", c) == ParseResult::NotCommand);

  // Build lines with a correct checksum to test field rules
  auto build = [](const char* body, char* out) {
    sprintf(out, "%s*%02X", body, checksum(body, strlen(body)));
  };
  char line[96];
  build("CMD,1,101,0,RUN", line);
  CHECK(parseCommand(line, c) == ParseResult::BadValue);
  build("CMD,1,0,-101,RUN", line);
  CHECK(parseCommand(line, c) == ParseResult::BadValue);
  build("CMD,1,0,0,GO", line);
  CHECK(parseCommand(line, c) == ParseResult::BadValue);
  build("CMD,1,0,0", line);
  CHECK(parseCommand(line, c) == ParseResult::BadFormat);
  build("CMD,1,0,0,RUN,9", line);
  CHECK(parseCommand(line, c) == ParseResult::BadFormat);
  build("CMD,1,5x,0,RUN", line);
  CHECK(parseCommand(line, c) == ParseResult::BadFormat);
  build("CMD,1,,0,RUN", line);
  CHECK(parseCommand(line, c) == ParseResult::BadFormat);
  build("CMD,-1,0,0,RUN", line);
  CHECK(parseCommand(line, c) == ParseResult::BadValue);
  build("CMD,0,0,0,RESET", line);
  CHECK(parseCommand(line, c) == ParseResult::Ok && c.mode == Mode::Reset);
}

static void testTelemetry() {
  Telemetry t;
  t.seq = 12;
  t.tMs = 34567;
  t.encMid = -120;
  t.encRear = 118;
  t.iMidMa = 350;
  t.iRearMa = 340;
  t.vBusMv = 23950;
  t.state = State::Run;
  t.faults = FAULT_NONE;
  char buf[128];
  const size_t n = formatTelemetry(t, buf, sizeof(buf));
  const char* body = "TLM,12,34567,-120,118,350,340,23950,RUN,00";
  char expected[128];
  sprintf(expected, "%s*%02X\n", body, checksum(body, strlen(body)));
  CHECK(n == strlen(expected));
  CHECK(strcmp(buf, expected) == 0);
  printf("sample telemetry: %s", buf);
  CHECK(formatTelemetry(t, buf, 10) == 0);  // buffer too small
}

// ----------------------------------------------------------- supervisor --
static Command cmd(Mode m, int v = 0) {
  Command c;
  c.mode = m;
  c.vMid = c.vRear = static_cast<int16_t>(v);
  return c;
}

// Run update() every 5 ms from t0 to t1 while optionally feeding commands.
static uint32_t runFor(Supervisor& s, uint32_t t0, uint32_t t1, Sensors& sens,
                       const Command* keepSending = nullptr, bool moveEncoders = true) {
  for (uint32_t t = t0; t <= t1; t += 5) {
    if (keepSending && t % 50 == 0) s.onCommand(*keepSending, t);
    if (moveEncoders) { sens.encMid += 1; sens.encRear += 1; }
    s.update(t, sens);
  }
  return t1;
}

static void testRunRampStop() {
  Limits l;
  Supervisor s(l);
  Sensors sens;
  CHECK(s.state() == State::Idle);
  const Command run60 = cmd(Mode::Run, 60);
  runFor(s, 0, 100, sens, &run60);
  CHECK(s.state() == State::Run);
  CHECK(s.outputMid() > 15 && s.outputMid() < 25);  // 200 %/s ramp -> ~20 % after 100 ms
  runFor(s, 105, 600, sens, &run60);
  CHECK(fabsf(s.outputMid() - 60) < 0.01f);
  const Command stop = cmd(Mode::Stop);
  s.onCommand(stop, 600);
  CHECK(s.state() == State::Idle);
  runFor(s, 605, 650, sens, &stop);
  CHECK(s.outputMid() > 0 && s.outputMid() < 60);  // still ramping down
  runFor(s, 655, 1100, sens, &stop);
  CHECK(s.outputMid() == 0);
  CHECK(s.faults() == FAULT_NONE);
}

static void testTimeout() {
  Limits l;
  Supervisor s(l);
  Sensors sens;
  // No fault before the first command
  runFor(s, 0, 1000, sens);
  CHECK(s.faults() == FAULT_NONE);
  const Command run50 = cmd(Mode::Run, 50);
  runFor(s, 1000, 1500, sens, &run50);
  CHECK(s.state() == State::Run);
  // Laptop goes silent at t=1500 (last command at 1500)
  runFor(s, 1505, 1745, sens);
  CHECK(s.state() == State::Run);  // 245 ms: still OK
  runFor(s, 1750, 1760, sens);
  CHECK(s.state() == State::Fault);
  CHECK(s.faults() == FAULT_CMD_TIMEOUT);
  CHECK(s.outputMid() == 0 && !s.driveEnabled());
  // RUN alone must not restart the robot
  s.onCommand(run50, 1800);
  s.update(1800, sens);
  CHECK(s.state() == State::Fault && s.outputMid() == 0);
  // STOP acknowledges -> IDLE, then RUN works again
  s.onCommand(cmd(Mode::Stop), 1850);
  CHECK(s.state() == State::Idle && s.faults() == FAULT_NONE);
  s.onCommand(run50, 1900);
  CHECK(s.state() == State::Run);
}

static void testEstop() {
  Limits l;
  Supervisor s(l);
  Sensors sens;
  const Command run50 = cmd(Mode::Run, 50);
  runFor(s, 0, 500, sens, &run50);
  s.onCommand(cmd(Mode::Estop), 500);
  CHECK(s.state() == State::Estop && s.outputMid() == 0 && !s.driveEnabled());
  s.onCommand(cmd(Mode::Stop), 550);
  CHECK(s.state() == State::Estop);  // STOP does not clear e-stop
  s.onCommand(run50, 600);
  CHECK(s.state() == State::Estop);
  s.onCommand(cmd(Mode::Reset), 650);
  CHECK(s.state() == State::Idle);
}

static void testStall() {
  Limits l;
  Supervisor s(l);
  Sensors sens;
  const Command run80 = cmd(Mode::Run, 80);
  runFor(s, 0, 300, sens, &run80);  // encoders moving
  CHECK(s.state() == State::Run);
  runFor(s, 305, 1000, sens, &run80, /*moveEncoders=*/false);  // wheel blocked
  CHECK(s.state() == State::Fault);
  CHECK(s.faults() & FAULT_ENC_STALL);
  s.onCommand(cmd(Mode::Reset), 1005);
  CHECK(s.state() == State::Idle && s.faults() == FAULT_NONE);
}

static void testOvercurrentAndLowVoltage() {
  Limits l;
  l.currentFitted = true;
  l.vbusFitted = true;
  Supervisor s(l);
  Sensors sens;
  sens.vBusMv = 24000;
  const Command run50 = cmd(Mode::Run, 50);
  runFor(s, 0, 300, sens, &run50);
  CHECK(s.state() == State::Run);

  sens.iMidMa = 2000;  // short spike: below 100 ms -> ignored
  runFor(s, 305, 350, sens, &run50);
  CHECK(s.state() == State::Run);
  sens.iMidMa = 300;
  runFor(s, 355, 400, sens, &run50);
  sens.iMidMa = 2000;  // sustained
  runFor(s, 405, 600, sens, &run50);
  CHECK(s.state() == State::Fault && (s.faults() & FAULT_OVERCURRENT));
  // RESET while the current is still high -> stays in FAULT
  s.onCommand(cmd(Mode::Reset), 600);
  CHECK(s.state() == State::Fault);
  sens.iMidMa = 0;
  runFor(s, 605, 650, sens);
  s.onCommand(cmd(Mode::Reset), 650);
  CHECK(s.state() == State::Idle && s.faults() == FAULT_NONE);

  sens.vBusMv = 18000;
  const Command stop = cmd(Mode::Stop);
  runFor(s, 655, 1300, sens, &stop);
  CHECK(s.state() == State::Fault && (s.faults() & FAULT_LOW_VBUS));
}

int main() {
  testParser();
  testTelemetry();
  testRunRampStop();
  testTimeout();
  testEstop();
  testStall();
  testOvercurrentAndLowVoltage();
  if (failures == 0) {
    printf("All host tests passed.\n");
    return 0;
  }
  printf("%d check(s) failed.\n", failures);
  return 1;
}
