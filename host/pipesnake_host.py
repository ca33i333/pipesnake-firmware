#!/usr/bin/env python3
"""PipeSnake operator tool — keyboard driving + telemetry logger (T-005).

Sends CMD lines at 20 Hz, reads TLM lines and saves every one to a CSV file.

Usage:
    pip install pyserial
    python host/pipesnake_host.py --port COM5              (Windows)
    python host/pipesnake_host.py --port /dev/ttyUSB0      (Linux / macOS)
    python host/pipesnake_host.py --port COM5 --listen     (log only, send nothing)

Keys:
    w / Up      faster forward  (+step %)
    s / Down    faster reverse  (-step %)
    space       STOP  (ramp to 0; also clears a comms-timeout fault)
    e           ESTOP (latched)
    r           RESET (clears ESTOP / faults if the cause is gone)
    q           quit  (sends STOP first)
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import threading
import time
from datetime import datetime

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    sys.exit("pyserial is missing: run  pip install pyserial")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ps_protocol import Telemetry, make_command, parse_telemetry  # noqa: E402

CMD_PERIOD_S = 0.05      # 20 Hz
RESET_REPEATS = 3        # send RESET this many times, then STOP


# --------------------------------------------------------------- keyboard --
class Keyboard:
    """Non-blocking single-key reader for Windows and Linux/macOS."""

    def __init__(self) -> None:
        self._win = os.name == "nt"
        self._old = None
        if not self._win:
            import termios
            import tty
            self._termios = termios
            self._old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())

    def close(self) -> None:
        if self._old is not None:
            self._termios.tcsetattr(sys.stdin, self._termios.TCSADRAIN, self._old)

    def get(self) -> str | None:
        """Return 'w', 's', ' ', 'e', 'r', 'q', 'up', 'down' or None."""
        if self._win:
            import msvcrt
            if not msvcrt.kbhit():
                return None
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):          # arrow keys come as 2 chars
                code = msvcrt.getwch()
                return {"H": "up", "P": "down"}.get(code)
            return ch.lower()
        import select
        if not select.select([sys.stdin], [], [], 0)[0]:
            return None
        ch = sys.stdin.read(1)
        if ch == "\x1b":                          # ESC [ A / ESC [ B
            seq = sys.stdin.read(2)
            return {"[A": "up", "[B": "down"}.get(seq)
        return ch.lower()


# ----------------------------------------------------------------- shared --
class Shared:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.speed = 0
        self.mode = "STOP"
        self.reset_left = 0
        self.cmd_seq = 0
        self.last_cmd = ""
        self.last_tlm: Telemetry | None = None
        self.last_tlm_time = 0.0
        self.tlm_count = 0
        self.bad_lines = 0
        self.running = True


def sender(ser: serial.Serial, sh: Shared) -> None:
    next_t = time.monotonic()
    while sh.running:
        with sh.lock:
            mode, speed = sh.mode, sh.speed
            if mode == "RESET":
                sh.reset_left -= 1
                if sh.reset_left <= 0:
                    sh.mode = "STOP"
            line = make_command(sh.cmd_seq, speed, speed, mode)
            sh.cmd_seq += 1
            sh.last_cmd = line.strip()
        ser.write(line.encode("ascii"))
        next_t += CMD_PERIOD_S
        time.sleep(max(0.0, next_t - time.monotonic()))


def reader(ser: serial.Serial, sh: Shared, log_path: str) -> None:
    t0 = time.monotonic()
    with open(log_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["host_time", "host_ms", "seq", "t_ms", "enc_mid", "enc_rear",
                    "i_mid_ma", "i_rear_ma", "v_bus_mv", "state", "fault_hex",
                    "last_cmd"])
        while sh.running:
            raw = ser.readline()
            if not raw:
                continue
            text = raw.decode("ascii", errors="replace")
            tlm = parse_telemetry(text)
            with sh.lock:
                if tlm is None:
                    sh.bad_lines += 1
                    continue
                sh.last_tlm = tlm
                sh.last_tlm_time = time.monotonic()
                sh.tlm_count += 1
                last_cmd = sh.last_cmd
            w.writerow([datetime.now().isoformat(timespec="milliseconds"),
                        int((time.monotonic() - t0) * 1000), tlm.seq, tlm.t_ms,
                        tlm.enc_mid, tlm.enc_rear, tlm.i_mid_ma, tlm.i_rear_ma,
                        tlm.v_bus_mv, tlm.state, f"{tlm.fault:02X}", last_cmd])
            f.flush()


def status_line(sh: Shared) -> str:
    with sh.lock:
        t = sh.last_tlm
        age = time.monotonic() - sh.last_tlm_time if t else None
        head = f"cmd {sh.mode:<5} {sh.speed:+4d}% | "
        if t is None:
            return head + "no telemetry yet"
        link = "LINK OK " if age < 0.5 else "NO TLM! "
        return (head + f"{link}{t.state:<5} fault={t.fault_text():<12} "
                f"enc={t.enc_mid}/{t.enc_rear} I={t.i_mid_ma}/{t.i_rear_ma}mA "
                f"V={t.v_bus_mv / 1000:.1f}V tlm={sh.tlm_count} bad={sh.bad_lines}")


def main() -> None:
    ap = argparse.ArgumentParser(description="PipeSnake operator tool")
    ap.add_argument("--port", required=True, help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--step", type=int, default=10, help="speed change per key press, %%")
    ap.add_argument("--max", type=int, default=60, help="speed limit for this session, %%")
    ap.add_argument("--logdir", default="logs")
    ap.add_argument("--listen", action="store_true", help="log telemetry only, send no commands")
    args = ap.parse_args()

    os.makedirs(args.logdir, exist_ok=True)
    log_path = os.path.join(args.logdir, datetime.now().strftime("run_%Y%m%d_%H%M%S.csv"))

    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    sh = Shared()
    threads = [threading.Thread(target=reader, args=(ser, sh, log_path), daemon=True)]
    if not args.listen:
        threads.append(threading.Thread(target=sender, args=(ser, sh), daemon=True))
    for th in threads:
        th.start()

    print(f"PipeSnake host | port {args.port} | log -> {log_path}")
    print("w/Up faster fwd | s/Down faster rev | space STOP | e ESTOP | r RESET | q quit\n")

    kb = Keyboard()
    try:
        while True:
            key = kb.get()
            if key == "q":
                break
            if key is not None and not args.listen:
                with sh.lock:
                    if key in ("w", "up"):
                        sh.speed = min(args.max, sh.speed + args.step)
                        sh.mode = "RUN"
                    elif key in ("s", "down"):
                        sh.speed = max(-args.max, sh.speed - args.step)
                        sh.mode = "RUN"
                    elif key == " ":
                        sh.speed, sh.mode = 0, "STOP"
                    elif key == "e":
                        sh.speed, sh.mode = 0, "ESTOP"
                    elif key == "r":
                        sh.speed, sh.mode, sh.reset_left = 0, "RESET", RESET_REPEATS
            sys.stdout.write("\r" + status_line(sh)[:150].ljust(150))
            sys.stdout.flush()
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        kb.close()
        if not args.listen:
            with sh.lock:
                sh.speed, sh.mode = 0, "STOP"
            time.sleep(0.3)  # let the sender push a few STOP commands
        sh.running = False
        time.sleep(0.3)
        ser.close()
        print(f"\nStopped. Log saved to {log_path}")


if __name__ == "__main__":
    main()
