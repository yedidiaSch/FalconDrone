#!/usr/bin/env python3
"""
Host test for wifi_telemetry/main/mav_split.c — the ESP32's UART-stream to
whole-MAVLink-frame cutter. Frames come from pymavlink (v1, v2, v2 signed)
with noise in between; every frame must come out whole and in order.

Run:  ../../venv/bin/python test_mav_split.py      (or pytest)
"""
import ctypes
import os
import subprocess
import sys

from pymavlink.dialects.v10 import common as mavlink1
from pymavlink.dialects.v20 import common as mavlink2

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, "..", "..", "wifi_telemetry", "main"))
OUT = os.path.join(HERE, "libmavsplit.so")


class MavSplit(ctypes.Structure):
    _fields_ = [("buf", ctypes.c_uint8 * 280), ("pos", ctypes.c_uint16), ("need", ctypes.c_uint16),
                ("done", ctypes.c_bool), ("skipped", ctypes.c_uint32)]


def build():
    src = os.path.join(SRC, "mav_split.c")
    deps = [src, os.path.join(SRC, "mav_split.h")]
    if not (os.path.exists(OUT) and all(os.path.getmtime(OUT) >= os.path.getmtime(d) for d in deps)):
        subprocess.run(["cc", "-std=gnu11", "-O1", "-Wall", "-Wextra", "-Werror", "-fPIC", "-shared",
                        f"-I{SRC}", "-o", OUT, src], check=True)
    lib = ctypes.CDLL(OUT)
    lib.mav_split_byte.restype = ctypes.c_bool
    return lib


lib = build()


def split(data):
    s = MavSplit()
    lib.mav_split_init(ctypes.byref(s))
    frames = []
    for b in data:
        if lib.mav_split_byte(ctypes.byref(s), ctypes.c_uint8(b)):
            frames.append(bytes(s.buf[:s.pos]))
    return frames, s.skipped


def v2(signed=False):
    m = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
    if signed:
        m.signing.secret_key = bytes(range(32))
        m.signing.link_id = 0
        m.signing.timestamp = 1
        m.signing.sign_outgoing = True
    return m


def test_v2_frames_with_noise():
    m = v2()
    frames = [bytes(mavlink2.MAVLink_heartbeat_message(2, 0, 0, 0, 3, 3).pack(m)),
              bytes(mavlink2.MAVLink_attitude_message(1, 0.1, 0.2, 0, 0, 0, 0).pack(m)),
              bytes(mavlink2.MAVLink_statustext_message(6, b"x" * 50, 0, 0).pack(m)),
              bytes(mavlink2.MAVLink_param_value_message(b"RATE_RLL_P", 0.6, 9, 16, 0).pack(m))]
    stream = b"\x00\x11noise" + frames[0] + frames[1] + b"\x42" + frames[2] + frames[3]
    got, skipped = split(stream)
    assert got == frames
    assert skipped == len(b"\x00\x11noise") + 1


def test_signed_v2_and_v1():
    signed = bytes(mavlink2.MAVLink_attitude_message(1, 0, 0, 0, 0, 0, 0).pack(v2(signed=True)))
    assert signed[2] & 0x01                         # incompat flag: signed
    old = bytes(mavlink1.MAVLink_heartbeat_message(2, 0, 0, 0, 3, 3).pack(
        mavlink1.MAVLink(None, srcSystem=1, srcComponent=1)))
    assert old[0] == 0xFE
    got, _ = split(signed + old + signed)
    assert got == [signed, old, signed]


def test_byte_at_a_time_and_max_length():
    m = v2()
    big = bytes(mavlink2.MAVLink_file_transfer_protocol_message(0, 1, 1, bytes(range(251))).pack(m))
    got, _ = split(big + big)
    assert got == [big, big] and len(big) <= 280


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"{len(tests) - failed}/{len(tests)} passed")
    sys.exit(1 if failed else 0)
