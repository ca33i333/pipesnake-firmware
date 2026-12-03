# PipeSnake firmware

ESP32 control firmware and laptop tools for **PipeSnake**, an in-pipe inspection robot (VinUniversity UROP, PI: Dr. Simon Park).

This is the **first version of the control commands** (task T-005): the robot takes drive commands from the laptop, stops safely when the link drops, and sends back encoder, current, voltage, state and fault data.

## 1. What is in the repo

```
include/config.h        pins, timings, fault limits (all [TBD] until hardware is chosen)
src/main.cpp            ESP32 main loop: link -> supervisor -> motors, telemetry out
src/protocol.*          CMD / TLM line parser + formatter (pure C++, unit-tested)
src/supervisor.*        state machine: RUN / STOP / ESTOP / RESET, timeout, faults, ramp
src/motor.*             motor driver channel (PWM + DIR + EN)
src/encoder.*           quadrature encoder counter (interrupts)
host/pipesnake_host.py  laptop tool: drive with the keyboard, log telemetry to CSV
host/ps_protocol.py     protocol helpers for Python (logger, analysis)
docs/PROTOCOL.md        message format, units, states, fault bits  <- read this first
test/host/              unit tests that run on a laptop (C++ and Python)
```

## 2. Protocol in one look

```
laptop -> robot, 20 Hz:  CMD,<seq>,<v_mid>,<v_rear>,<RUN|STOP|ESTOP|RESET>*CS
robot -> laptop, 10 Hz:  TLM,<seq>,<t_ms>,<enc_mid>,<enc_rear>,<I_mid>,<I_rear>,<V_bus>,<state>,<fault>*CS
```

- No valid command for 250 ms → motors off, `CMD_TIMEOUT` fault.
- After a timeout the operator must send STOP before RUN works again.
- ESTOP is latched until RESET.
- Full details: [docs/PROTOCOL.md](docs/PROTOCOL.md).

## 3. Build and upload (PlatformIO)

1. Install VS Code + the PlatformIO extension (or `pip install platformio`).
2. Pick an environment:
   - `esp32dev_bench` — USB link, **no encoders** (first test with bare motors)
   - `esp32dev` — USB link, encoders on
   - `esp32dev_rs485` — RS-485 tether link
3. Upload: `pio run -e esp32dev_bench -t upload`

Before connecting motors, check every pin in `include/config.h` against the real wiring.

## 4. Drive it from the laptop

```
pip install pyserial
python host/pipesnake_host.py --port COM5 --max 40
```

| Key | Action |
|---|---|
| w / ↑ | faster forward (+10 %) |
| s / ↓ | faster reverse (−10 %) |
| space | STOP |
| e | ESTOP |
| r | RESET |
| q | quit (sends STOP first) |

- Every telemetry line is saved to `logs/run_<date>_<time>.csv`.
- `--listen` logs telemetry without sending commands.
- Quick timeout test: start driving, then unplug the USB cable or close the tool → motors must stop within 250 ms.

## 5. Run the tests (no ESP32 needed)

```
g++ -std=c++17 -Wall -Iinclude -Isrc test/host/test_main.cpp src/protocol.cpp src/supervisor.cpp -o build_test
./build_test
python test/host/test_ps_protocol.py
```

## 6. Status and next steps

- [x] Command parser with checksum, range checks
- [x] Supervisor: states, 250 ms timeout, e-stop latch, over-current / low-voltage / stall faults, ramp limit
- [x] Laptop keyboard tool + CSV logger
- [ ] Not yet flashed on real hardware
- [ ] Confirm pins, sensors and limits with EE (IF-009, IF-010)
- [ ] Wheel-speed loop on encoders (v_mid / v_rear in mm/s instead of % PWM)
- [ ] Lighting command (IF-013), IMU fields
