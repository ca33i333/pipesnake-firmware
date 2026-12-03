// =============================================================================
// PipeSnake firmware — build-time configuration
// -----------------------------------------------------------------------------
// Every value marked [TBD] is a placeholder. It must be confirmed against the
// real hardware (EE: IF-008/IF-009/IF-010) before the robot goes in the pipe.
// =============================================================================
#pragma once

// -----------------------------------------------------------------------------
// 1. Link to the operator laptop (IF-018)
// -----------------------------------------------------------------------------
// LINK_USB    : USB-serial on the DevKit (bench testing, no RS-485 adapter).
// LINK_RS485  : UART2 + RS-485 transceiver (e.g. MAX3485) down the tether.
#define LINK_USB   0
#define LINK_RS485 1

#ifndef PS_LINK
#define PS_LINK LINK_USB
#endif

#define LINK_BAUD 115200

// RS-485 pins (only used when PS_LINK == LINK_RS485)              [TBD]
#define RS485_RX_PIN 16
#define RS485_TX_PIN 17
#define RS485_DE_PIN 4   // driver-enable (DE and /RE tied together)

// Half-duplex (2-wire) RS-485 cannot have both sides talking at once.
// 1 = only send telemetry right after a command is received (reply mode).
// 0 = send telemetry on a fixed 10 Hz timer (USB or 4-wire full duplex).
#ifndef RS485_HALF_DUPLEX
#define RS485_HALF_DUPLEX 1
#endif

// -----------------------------------------------------------------------------
// 2. Timing (from T-005 draft)
// -----------------------------------------------------------------------------
#define CMD_TIMEOUT_MS      250   // stop motors if no valid command for this long
#define TELEMETRY_PERIOD_MS 100   // 10 Hz
#define CONTROL_PERIOD_MS   5     // 200 Hz supervisor / slew update

// -----------------------------------------------------------------------------
// 3. Motor drivers (IF-009): PWM + DIR + EN per driver                 [TBD]
// -----------------------------------------------------------------------------
// "mid" = middle traction body, "rear" = rear traction body.
#define MOTOR_MID_PWM_PIN  25
#define MOTOR_MID_DIR_PIN  26
#define MOTOR_MID_EN_PIN   27
#define MOTOR_MID_INVERT   false   // flip if the body drives backwards

#define MOTOR_REAR_PWM_PIN 32
#define MOTOR_REAR_DIR_PIN 33
#define MOTOR_REAR_EN_PIN  13
#define MOTOR_REAR_INVERT  false

#define MOTOR_PWM_FREQ_HZ  20000  // above hearing range
#define MOTOR_PWM_BITS     10     // 0..1023

// Max change of motor output, in % of full duty per second (smooth start/stop,
// idea taken from REPO ESP32 SnakeRobot). 200 %/s = 0 -> 100 % in 0.5 s.
#define SLEW_RATE_PCT_PER_S 200.0f

// -----------------------------------------------------------------------------
// 4. Encoders (IF-004)                                                 [TBD]
// -----------------------------------------------------------------------------
#ifndef ENCODERS_FITTED
#define ENCODERS_FITTED 1
#endif
#define ENC_MID_A_PIN       18
#define ENC_MID_B_PIN       19
#define ENC_REAR_A_PIN      23
#define ENC_REAR_B_PIN      5     // GPIO5 is a strapping pin: keep pulled high at boot
#define ENC_MID_INVERT      false
#define ENC_REAR_INVERT     false

// Encoder stall: motor output >= STALL_MIN_DUTY_PCT but no counts for STALL_TIME_MS.
#define STALL_MIN_DUTY_PCT  30.0f
#define STALL_TIME_MS       500

// -----------------------------------------------------------------------------
// 5. Current and bus-voltage sensing (IF-010)                          [TBD]
// -----------------------------------------------------------------------------
// Use ADC1 pins only (ADC2 conflicts with Wi-Fi).
#ifndef CURRENT_SENSE_FITTED
#define CURRENT_SENSE_FITTED 0     // set to 1 when current sensors are wired
#endif
#define I_MID_ADC_PIN        36
#define I_REAR_ADC_PIN       39
#define I_MA_PER_MV          1.0f  // sensor gain: mA of motor current per mV at the pin

#ifndef VBUS_SENSE_FITTED
#define VBUS_SENSE_FITTED 0     // set to 1 when the voltage divider is wired
#endif
#define VBUS_ADC_PIN         34
#define VBUS_DIVIDER_RATIO   11.0f // e.g. 100k / 10k divider -> x11

// Fault limits                                                         [TBD]
#define OVERCURRENT_MA       1200  // per channel (2x N20 near stall ~ 1.2 A, DEC-004 estimate)
#define OVERCURRENT_TIME_MS  100   // must last this long (ignore start-up spikes)
#define LOW_VBUS_MV          20000 // assumes 24 V tether supply (DEC-004 proposal)
#define LOW_VBUS_TIME_MS     500
