"""PipeSnake command / telemetry protocol — laptop side (T-005, IF-018).

Mirrors src/protocol.cpp on the ESP32. See docs/PROTOCOL.md.

    CMD,<seq>,<v_mid>,<v_rear>,<mode>*CS
    TLM,<seq>,<t_ms>,<enc_mid>,<enc_rear>,<I_mid>,<I_rear>,<V_bus>,<state>,<fault>*CS

CS = XOR of all characters before '*', as 2 hex digits.
"""
from __future__ import annotations

from dataclasses import dataclass

MODES = ("RUN", "STOP", "ESTOP", "RESET")

# Fault bits (telemetry <fault> field)
FAULT_OVERCURRENT = 0x01
FAULT_LOW_VBUS = 0x02
FAULT_CMD_TIMEOUT = 0x04
FAULT_ENC_STALL = 0x08

FAULT_NAMES = {
    FAULT_OVERCURRENT: "OVERCURRENT",
    FAULT_LOW_VBUS: "LOW_VBUS",
    FAULT_CMD_TIMEOUT: "CMD_TIMEOUT",
    FAULT_ENC_STALL: "ENC_STALL",
}

TLM_FIELDS = ("seq", "t_ms", "enc_mid", "enc_rear", "i_mid_ma", "i_rear_ma", "v_bus_mv", "state", "fault")


def checksum(body: str) -> int:
    """XOR of every character in `body`."""
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs


def make_command(seq: int, v_mid: int, v_rear: int, mode: str) -> str:
    """Build one command line, including the trailing newline."""
    if mode not in MODES:
        raise ValueError(f"unknown mode {mode!r}")
    v_mid = max(-100, min(100, int(v_mid)))
    v_rear = max(-100, min(100, int(v_rear)))
    body = f"CMD,{seq},{v_mid},{v_rear},{mode}"
    return f"{body}*{checksum(body):02X}\n"


@dataclass
class Telemetry:
    seq: int
    t_ms: int
    enc_mid: int
    enc_rear: int
    i_mid_ma: int
    i_rear_ma: int
    v_bus_mv: int
    state: str
    fault: int

    def fault_text(self) -> str:
        names = [name for bit, name in FAULT_NAMES.items() if self.fault & bit]
        return "|".join(names) if names else "-"


def parse_telemetry(line: str) -> Telemetry | None:
    """Return a Telemetry object, or None if the line is not a valid TLM line."""
    line = line.strip()
    if not line.startswith("TLM,") or "*" not in line:
        return None
    body, _, cs_text = line.rpartition("*")
    try:
        if len(cs_text) != 2 or int(cs_text, 16) != checksum(body):
            return None
        parts = body.split(",")[1:]
        if len(parts) != len(TLM_FIELDS):
            return None
        nums = [int(p) for p in parts[:7]]
        return Telemetry(*nums, state=parts[7], fault=int(parts[8], 16))
    except (ValueError, UnicodeEncodeError):
        return None
