// =============================================================================
// PipeSnake — ESP32 control firmware, first version (T-005)
// -----------------------------------------------------------------------------
// What it does:
//   1. Reads CMD lines from the laptop (USB-serial or RS-485 tether).
//   2. Runs the supervisor (RUN / STOP / ESTOP / RESET, 250 ms timeout, faults).
//   3. Drives the middle and rear traction motors (PWM + DIR + EN).
//   4. Sends TLM lines back at 10 Hz (encoders, current, bus voltage, state, faults).
//
// Open-loop for now: v_mid / v_rear are % of full PWM. A wheel-speed loop on
// the encoders is the next step once motors and encoders are chosen (T-006).
// =============================================================================
#include <Arduino.h>

#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "protocol.h"
#include "supervisor.h"

namespace {

// ---------------------------------------------------------------- hardware --
Motor motorMid(MOTOR_MID_PWM_PIN, MOTOR_MID_DIR_PIN, MOTOR_MID_EN_PIN, 0, MOTOR_MID_INVERT);
Motor motorRear(MOTOR_REAR_PWM_PIN, MOTOR_REAR_DIR_PIN, MOTOR_REAR_EN_PIN, 1, MOTOR_REAR_INVERT);

#if ENCODERS_FITTED
Encoder encMid(ENC_MID_A_PIN, ENC_MID_B_PIN, ENC_MID_INVERT);
Encoder encRear(ENC_REAR_A_PIN, ENC_REAR_B_PIN, ENC_REAR_INVERT);
#endif

#if PS_LINK == LINK_RS485
HardwareSerial& link = Serial2;
#else
HardwareSerial& link = Serial;
#endif

// --------------------------------------------------------------- supervisor --
ps::Limits makeLimits() {
  ps::Limits l;
  l.cmdTimeoutMs = CMD_TIMEOUT_MS;
  l.slewPctPerS = SLEW_RATE_PCT_PER_S;
  l.encodersFitted = ENCODERS_FITTED;
  l.stallMinDutyPct = STALL_MIN_DUTY_PCT;
  l.stallTimeMs = STALL_TIME_MS;
  l.currentFitted = CURRENT_SENSE_FITTED;
  l.overcurrentMa = OVERCURRENT_MA;
  l.overcurrentTimeMs = OVERCURRENT_TIME_MS;
  l.vbusFitted = VBUS_SENSE_FITTED;
  l.lowVbusMv = LOW_VBUS_MV;
  l.lowVbusTimeMs = LOW_VBUS_TIME_MS;
  return l;
}

ps::Supervisor supervisor(makeLimits());

// ------------------------------------------------------------------- state --
char lineBuf[96];
size_t lineLen = 0;
bool lineOverflow = false;

uint32_t tlmSeq = 0;
uint32_t lastTlmMs = 0;
uint32_t lastControlMs = 0;
bool replyPending = false;  // half-duplex: send TLM after a command
ps::Sensors sensors;

// ----------------------------------------------------------------- helpers --
uint16_t readCurrentMa(uint8_t pin) {
#if CURRENT_SENSE_FITTED
  return static_cast<uint16_t>(analogReadMilliVolts(pin) * I_MA_PER_MV);
#else
  (void)pin;
  return 0;
#endif
}

uint16_t readVbusMv() {
#if VBUS_SENSE_FITTED
  const float mv = analogReadMilliVolts(VBUS_ADC_PIN) * VBUS_DIVIDER_RATIO;
  return static_cast<uint16_t>(mv > 65535.0f ? 65535.0f : mv);
#else
  return 0;
#endif
}

void readSensors() {
#if ENCODERS_FITTED
  sensors.encMid = encMid.count();
  sensors.encRear = encRear.count();
#endif
  sensors.iMidMa = readCurrentMa(I_MID_ADC_PIN);
  sensors.iRearMa = readCurrentMa(I_REAR_ADC_PIN);
  sensors.vBusMv = readVbusMv();
}

void linkWrite(const char* text, size_t len) {
#if PS_LINK == LINK_RS485
  digitalWrite(RS485_DE_PIN, HIGH);  // take the bus
  link.write(reinterpret_cast<const uint8_t*>(text), len);
  link.flush();                      // wait until the last byte has left
  digitalWrite(RS485_DE_PIN, LOW);   // release the bus
#else
  link.write(reinterpret_cast<const uint8_t*>(text), len);
#endif
}

void sendTelemetry(uint32_t nowMs) {
  ps::Telemetry t;
  t.seq = tlmSeq++;
  t.tMs = nowMs;
  t.encMid = sensors.encMid;
  t.encRear = sensors.encRear;
  t.iMidMa = sensors.iMidMa;
  t.iRearMa = sensors.iRearMa;
  t.vBusMv = sensors.vBusMv;
  t.state = supervisor.state();
  t.faults = supervisor.faults();

  char out[128];
  const size_t n = ps::formatTelemetry(t, out, sizeof(out));
  if (n > 0) linkWrite(out, n);
  lastTlmMs = nowMs;
}

void handleLine(const char* line) {
  ps::Command cmd;
  if (ps::parseCommand(line, cmd) == ps::ParseResult::Ok) {
    supervisor.onCommand(cmd, millis());
    replyPending = true;
  }
  // Bad lines are dropped silently: the 250 ms timeout covers a broken link.
}

void pollLink() {
  while (link.available() > 0) {
    const char c = static_cast<char>(link.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (!lineOverflow && lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineOverflow = true;  // too long: throw the whole line away
    }
  }
}

}  // namespace

// ==================================================================== setup ==
void setup() {
  // Motors first, so the drivers are disabled as early as possible.
  motorMid.begin(MOTOR_PWM_FREQ_HZ, MOTOR_PWM_BITS);
  motorRear.begin(MOTOR_PWM_FREQ_HZ, MOTOR_PWM_BITS);

#if ENCODERS_FITTED
  encMid.begin();
  encRear.begin();
#endif

#if CURRENT_SENSE_FITTED || VBUS_SENSE_FITTED
  analogReadResolution(12);
#endif

#if PS_LINK == LINK_RS485
  pinMode(RS485_DE_PIN, OUTPUT);
  digitalWrite(RS485_DE_PIN, LOW);  // listen by default
  Serial2.begin(LINK_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
#else
  Serial.begin(LINK_BAUD);
#endif
}

// ===================================================================== loop ==
void loop() {
  pollLink();

  const uint32_t now = millis();

  // Supervisor + motors at a fixed rate
  if (now - lastControlMs >= CONTROL_PERIOD_MS) {
    lastControlMs = now;
    readSensors();
    supervisor.update(now, sensors);
    const bool enable = supervisor.driveEnabled();
    motorMid.set(supervisor.outputMid(), enable);
    motorRear.set(supervisor.outputRear(), enable);
  }

  // Telemetry
#if PS_LINK == LINK_RS485 && RS485_HALF_DUPLEX
  // Only talk right after the laptop has spoken, so we never collide.
  if (replyPending && now - lastTlmMs >= TELEMETRY_PERIOD_MS) sendTelemetry(now);
  replyPending = false;
#else
  if (now - lastTlmMs >= TELEMETRY_PERIOD_MS) sendTelemetry(now);
#endif
}
