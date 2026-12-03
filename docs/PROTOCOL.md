# PipeSnake command and telemetry protocol — v0.1 (draft)

> Task: T-005 · Interface: IF-018 (CS ↔ operator laptop) · Requirements: REQ-007, REQ-012, REQ-P01
> Status: **draft for comment by Minh (EE) and Tram (DS)**. Nothing here is fixed until agreed and recorded in the System Interface Matrix.

## 1. Link
- 1.1 Bench: USB-serial on the ESP32 DevKit, 115200 baud, 8N1.
- 1.2 Robot: RS-485 down the tether, 115200 baud, 8N1 (UART2 + transceiver, DE pin switched by firmware).
- 1.3 One ASCII line per message, ended with `\n` (`\r` is ignored). Max line length 95 characters.
- 1.4 Checksum: `*CS` at the end. `CS` = XOR of every character before `*`, as 2 hex digits (like NMEA 0183). Lines with a missing or wrong checksum are dropped.

## 2. Command — laptop → robot, 20 Hz

```
CMD,<seq>,<v_mid>,<v_rear>,<mode>*CS
CMD,1,50,50,RUN*32
```

| Field | Type | Unit / range | Meaning |
|---|---|---|---|
| seq | integer ≥ 0 | — | Counts up by 1 per command (for logging and spotting lost lines) |
| v_mid | integer | % of full speed, −100…100 | Middle traction body. + = forward |
| v_rear | integer | % of full speed, −100…100 | Rear traction body. + = forward |
| mode | text | RUN / STOP / ESTOP / RESET | See section 4 |

- 2.1 Speeds outside −100…100 make the whole line invalid (not clamped).
- 2.2 v1 is **open loop**: % = % of PWM duty. Once motors and encoders are chosen (T-006), the unit becomes wheel speed in mm/s with an encoder speed loop.
- 2.3 `RESET` is a **proposed addition** to the Week 5 draft (needed to clear a latched e-stop without a power cycle).

## 3. Telemetry — robot → laptop, 10 Hz

```
TLM,<seq>,<t_ms>,<enc_mid>,<enc_rear>,<I_mid>,<I_rear>,<V_bus>,<state>,<fault>*CS
TLM,12,34567,-120,118,350,340,23950,RUN,00*1A
```

| Field | Type | Unit | Meaning |
|---|---|---|---|
| seq | integer | — | Telemetry counter |
| t_ms | integer | ms | Robot clock since boot (shared time base, REQ-P02 / IF-014) |
| enc_mid, enc_rear | signed integer | counts | Encoder counts since boot (x2 decoding) |
| I_mid, I_rear | integer | mA | Motor current per channel (0 until sensors are fitted) |
| V_bus | integer | mV | Bus voltage (0 until the divider is fitted) |
| state | text | — | IDLE / RUN / ESTOP / FAULT |
| fault | 2 hex digits | bit mask | See section 5 |

- 3.1 Distance (for Tram, T-015): `distance = counts / (counts per wheel turn) × π × wheel diameter`. Counts per wheel turn = encoder CPR × 2 (x2 decoding) × gear ratio.
- 3.2 Half-duplex RS-485: two-wire RS-485 cannot carry both sides at once. The firmware therefore sends telemetry **only right after a valid command** (at most every 100 ms → 10 Hz with 20 Hz commands). USB and 4-wire RS-485 use a free-running 10 Hz timer.

## 4. States and stop rules

| From | Event | To | Motors |
|---|---|---|---|
| IDLE | RUN | RUN | Ramp to target |
| RUN | STOP | IDLE | Ramp to 0 |
| any | ESTOP | ESTOP (latched) | Off at once, drivers disabled |
| any (not ESTOP) | Fault | FAULT | Off at once, drivers disabled |
| FAULT (timeout only) | STOP | IDLE | Off |
| ESTOP / FAULT | RESET | IDLE if the cause has gone, else stays | Off |
| ESTOP / FAULT | RUN | no change (ignored) | Off |

- 4.1 **Comms loss**: no valid command for **250 ms** → FAULT with `CMD_TIMEOUT`, motors off. The timer starts only after the first valid command after boot.
- 4.2 After a comms loss the robot does **not** restart by itself when commands come back. The operator must send STOP first, then RUN.
- 4.3 Ramp (slew) limit: 200 % per second (0 → 100 % in 0.5 s). Also used for STOP. ESTOP and faults skip the ramp.

## 5. Fault bits

| Bit | Hex | Name | Rule (placeholder limits in `include/config.h`) |
|---|---|---|---|
| 0 | 01 | OVERCURRENT | Channel current > 1200 mA for 100 ms [TBD with Minh] |
| 1 | 02 | LOW_VBUS | Bus voltage < 20.0 V for 500 ms (assumes 24 V tether, DEC-004) [TBD] |
| 2 | 04 | CMD_TIMEOUT | No valid command for 250 ms |
| 3 | 08 | ENC_STALL | Output ≥ 30 % but no encoder counts for 500 ms |

## 6. Open points
- 6.1 Minh: current sensor part + gain, voltage divider, driver pin type (PWM/DIR/EN vs IN1/IN2), RS-485 transceiver, 2-wire vs 4-wire.
- 6.2 Tram: are these fields enough for the run log and the T-008 thresholds? Is `t_ms` enough to line up with video?
- 6.3 Lighting command (IF-013) and IMU fields are not in v0.1.
- 6.4 PI plan mentions a laptop/ROS 2 stack — check if ROS 2 is wanted for V1. This line protocol can sit under a ROS 2 node later.
