"""Tests for host/ps_protocol.py.  Run:  python test/host/test_ps_protocol.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "host"))
from ps_protocol import (FAULT_CMD_TIMEOUT, FAULT_ENC_STALL, checksum,  # noqa: E402
                         make_command, parse_telemetry)


def test_command_matches_firmware_fixtures():
    # Same lines as test/host/test_main.cpp (checked by the C++ parser)
    assert make_command(1, 50, 50, "RUN") == "CMD,1,50,50,RUN*32\n"
    assert make_command(7, -30, -30, "RUN") == "CMD,7,-30,-30,RUN*34\n"
    assert make_command(2, 0, 0, "STOP") == "CMD,2,0,0,STOP*60\n"
    assert make_command(3, 0, 0, "ESTOP") == "CMD,3,0,0,ESTOP*24\n"


def test_speed_is_clamped():
    assert make_command(1, 150, -150, "RUN").startswith("CMD,1,100,-100,RUN*")


def test_parse_telemetry():
    body = "TLM,12,34567,-120,118,350,340,23950,RUN,0C"
    t = parse_telemetry(f"{body}*{checksum(body):02X}\r\n")
    assert t is not None
    assert (t.seq, t.t_ms, t.enc_mid, t.enc_rear) == (12, 34567, -120, 118)
    assert (t.i_mid_ma, t.i_rear_ma, t.v_bus_mv, t.state) == (350, 340, 23950, "RUN")
    assert t.fault == FAULT_CMD_TIMEOUT | FAULT_ENC_STALL
    assert t.fault_text() == "CMD_TIMEOUT|ENC_STALL"


def test_reject_bad_telemetry():
    body = "TLM,12,34567,-120,118,350,340,23950,RUN,00"
    good_cs = checksum(body)
    assert parse_telemetry(f"{body}*{(good_cs ^ 1):02X}") is None  # bad checksum
    assert parse_telemetry(body) is None                            # no checksum
    short = "TLM,1,2,3"
    assert parse_telemetry(f"{short}*{checksum(short):02X}") is None
    assert parse_telemetry("garbage") is None


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok ", name)
    print("All Python tests passed.")
