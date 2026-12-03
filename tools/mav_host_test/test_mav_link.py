#!/usr/bin/env python3
"""
Host test for Core/Src/mav_link.c: the firmware module is built natively
(build() -> libmavtest.so, with stubs for the logger, flight controller,
arming and radio) and pymavlink plays the ground station. Every frame the
"drone" sends must parse with pymavlink — that checks framing, CRC_EXTRA and
sequence numbers against the reference implementation.

Run:  ../../venv/bin/python test_mav_link.py      (or pytest)
"""
import ctypes
import os
import subprocess
import sys

from pymavlink.dialects.v20 import common as mavlink2

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))


def build():
    """Compile mav_link.c + stubs.c into libmavtest.so with the host compiler."""
    out = os.path.join(HERE, "libmavtest.so")
    srcs = [os.path.join(ROOT, "Core/Src/mav_link.c"), os.path.join(HERE, "stubs.c")]
    deps = srcs + [os.path.join(ROOT, "Core/Inc/mav_link.h"), os.path.join(ROOT, "Core/Inc/mav_radio.h"),
                   os.path.join(HERE, "stubs/main.h"), os.path.abspath(__file__)]
    if os.path.exists(out) and all(os.path.getmtime(out) >= os.path.getmtime(d) for d in deps):
        return out
    inc = ["stubs", "Core/Inc", "shared/rc_protocol/include", "Middlewares/Third_Party/mavlink"]
    cmd = (["cc", "-std=gnu11", "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
            "-Werror", "-fPIC", "-shared", "-DFALCON_MAV_RADIO", "-o", out]
           + [f"-I{os.path.join(HERE, i) if i == 'stubs' else os.path.join(ROOT, i)}" for i in inc]
           + srcs + ["-lm"])
    subprocess.run(cmd, check=True)
    return out


lib = ctypes.CDLL(build())
lib.test_get_gain.restype = ctypes.c_float
lib.test_tick.argtypes = [ctypes.c_uint32, ctypes.c_int] + [ctypes.c_float] * 5
lib.Mav_IsActive.restype = ctypes.c_bool
lib.Log_Data.argtypes = [ctypes.c_char_p]

RC_LINK_NONE, RC_LINK_UP, RC_LINK_LOST = 0, 1, 2   # rc_link.h order
ARMED = 1
PARAM_COUNT = 16


class Gcs:
    """pymavlink encoder (sysid 255, like QGC) + decoder for one link's output.
    link="usb" is USART2 (needs MAVLink mode), link="radio" is USART1."""

    def __init__(self, link="usb"):
        self.enc = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self.dec = mavlink2.MAVLink(None)
        self.dec.robust_parsing = False
        self.rx = lib.test_rx if link == "usb" else lib.test_radio_rx
        self.take = lib.test_take_output if link == "usb" else lib.test_take_radio_output

    def send(self, msg, now=0):
        self.send_raw(bytes(msg.pack(self.enc)), now)

    def send_raw(self, data, now=0):
        buf = (ctypes.c_uint8 * max(1, len(data))).from_buffer_copy(data or b"\0")
        self.rx(buf, len(data), now)

    def output(self):
        buf = (ctypes.c_uint8 * (1 << 20))()
        n = self.take(buf, len(buf))
        return bytes(buf[:n])

    def frames(self):
        data = self.output()
        msgs = self.dec.parse_buffer(data) or []
        # Everything must parse: no leftover bytes, no bad CRC.
        assert not any(m.get_type() == "BAD_DATA" for m in msgs), msgs
        return msgs


def tick_range(t0, t1, have_imu=True, roll=10.0, pitch=-5.0):
    for t in range(t0, t1, 2):          # 500 Hz, like ControlTask
        lib.test_tick(t, int(have_imu), roll, pitch, 30.0, -15.0, 5.0)


def of(msgs, kind):
    return [m for m in msgs if m.get_type() == kind]


def drain():
    Gcs("usb").output()
    Gcs("radio").output()


def setup_active(gcs=None, usb=True):
    """Fresh links (default rates, no GCS), empty outputs, USB in MAVLink mode."""
    lib.Mav_SetActive(False)
    lib.Mav_Init()
    lib.test_set_queue_space(16)
    lib.test_set_radio_room(1 << 30)
    lib.test_set_arm(0)
    lib.test_set_mode(0)
    if usb:
        lib.Mav_SetActive(True)
    drain()


# ── tests ─────────────────────────────────────────────────────────────────

def test_usb_in_csv_mode_gets_no_frames():
    setup_active(usb=False)
    tick_range(0, 1000)
    assert Gcs("usb").output() == b""
    assert of(Gcs("radio").frames(), "HEARTBEAT")         # the radio link always runs


def test_streams_and_rates():
    gcs = Gcs()
    setup_active(gcs)
    lib.test_set_link(RC_LINK_UP, 90, 500, 1000, -1000, 0, 0x03)
    tick_range(10_000, 12_000)          # 2 s
    msgs = gcs.frames()
    assert len(of(msgs, "HEARTBEAT")) == 2
    assert len(of(msgs, "SYS_STATUS")) == 2
    assert 99 <= len(of(msgs, "ATTITUDE")) <= 101
    assert 19 <= len(of(msgs, "SERVO_OUTPUT_RAW")) <= 21
    assert 19 <= len(of(msgs, "RC_CHANNELS")) <= 21

    hb = of(msgs, "HEARTBEAT")[0]
    assert hb.type == mavlink2.MAV_TYPE_QUADROTOR
    assert hb.autopilot == mavlink2.MAV_AUTOPILOT_GENERIC
    assert hb.system_status == mavlink2.MAV_STATE_STANDBY
    assert not hb.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
    assert hb.get_srcSystem() == 1 and hb.get_srcComponent() == 1

    att = of(msgs, "ATTITUDE")[0]
    assert abs(att.roll - 0.1745) < 1e-3 and abs(att.pitch + 0.0873) < 1e-3
    assert abs(att.rollspeed - 0.5236) < 1e-3

    servo = of(msgs, "SERVO_OUTPUT_RAW")[0]
    assert (servo.servo1_raw, servo.servo4_raw) == (1100, 1400)

    rc = of(msgs, "RC_CHANNELS")[0]
    assert (rc.chan1_raw, rc.chan2_raw, rc.chan3_raw) == (2000, 1000, 1500)
    assert (rc.chan5_raw, rc.chan6_raw, rc.chancount) == (2000, 2000, 6)
    assert rc.rssi == 228

    sys_status = of(msgs, "SYS_STATUS")[0]
    assert sys_status.drop_rate_comm == 1000           # 10 % RC loss, in c%
    assert sys_status.onboard_control_sensors_health & mavlink2.MAV_SYS_STATUS_SENSOR_RC_RECEIVER

    # Sequence numbers run without gaps.
    seqs = [m.get_seq() for m in msgs]
    assert all((b - a) % 256 == 1 for a, b in zip(seqs, seqs[1:]))


def test_armed_heartbeat_and_angle_mode():
    gcs = Gcs()
    setup_active(gcs)
    lib.test_set_arm(ARMED)
    lib.test_set_mode(1)
    tick_range(20_000, 20_010)
    hb = of(gcs.frames(), "HEARTBEAT")[0]
    assert hb.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED
    assert hb.base_mode & mavlink2.MAV_MODE_FLAG_STABILIZE_ENABLED
    assert hb.custom_mode == 1 and hb.system_status == mavlink2.MAV_STATE_ACTIVE
    lib.test_set_mode(0)


def test_imu_loss_is_critical():
    gcs = Gcs()
    setup_active(gcs)
    tick_range(30_000, 30_010)
    gcs.output()
    tick_range(30_010, 30_200, have_imu=False)   # sample is "fresh" for 100 ms
    gcs.output()
    tick_range(30_200, 31_500, have_imu=False)
    msgs = gcs.frames()
    assert not of(msgs, "ATTITUDE")
    assert all(h.system_status == mavlink2.MAV_STATE_CRITICAL for h in of(msgs, "HEARTBEAT"))


def test_statustext_single_and_chunked():
    gcs = Gcs()
    setup_active(gcs)
    lib.Log_Print(b"[ARM] ARMED\r\n")
    m = of(gcs.frames(), "STATUSTEXT")
    assert len(m) == 1 and m[0].text == "[ARM] ARMED" and m[0].id == 0

    long = ("[IMU] " + "x" * 114).encode()          # 120 chars -> 50+50+20
    lib.Log_Print(long + b"\r\n")
    chunks = of(gcs.frames(), "STATUSTEXT")
    assert [c.chunk_seq for c in chunks] == [0, 1, 2]
    assert len({c.id for c in chunks}) == 1 and chunks[0].id != 0
    assert "".join(c.text for c in chunks) == long.decode()

    exact = b"y" * 100                              # multiple of 50 -> empty terminator
    lib.Log_Print(exact)
    chunks = of(gcs.frames(), "STATUSTEXT")
    assert [len(c.text) for c in chunks] == [50, 50, 0]

    lib.Log_Print(b"[IMU] Calibration FAILED\r\n")
    assert of(gcs.frames(), "STATUSTEXT")[0].severity == mavlink2.MAV_SEVERITY_ERROR


def test_param_list_is_paced_and_complete():
    gcs = Gcs()
    setup_active(gcs)
    for loop in range(5):
        lib.FlightCtrl_SetGains(loop, ctypes.c_float(0.5 + loop), ctypes.c_float(0.1), ctypes.c_float(0.01))
    gcs.send(mavlink2.MAVLink_param_request_list_message(1, 1))

    lib.test_set_queue_space(3)                     # nearly full queue: must wait
    tick_range(40_000, 40_100)
    assert not of(gcs.frames(), "PARAM_VALUE")

    lib.test_set_queue_space(16)
    tick_range(40_100, 40_400)
    params = of(gcs.frames(), "PARAM_VALUE")
    assert [p.param_index for p in params] == list(range(PARAM_COUNT))
    names = [p.param_id for p in params]
    assert names[0] == "RATE_RLL_P" and names[14] == "ANG_PIT_D" and names[15] == "TEL_MODE"
    assert all(p.param_count == PARAM_COUNT for p in params)
    assert abs(params[3].param_value - 1.5) < 1e-6   # RATE_PIT_P
    assert params[15].param_value == 1.0


def test_param_set_read_and_reject():
    gcs = Gcs()
    setup_active(gcs)
    lib.FlightCtrl_SetGains(0, ctypes.c_float(0.6), ctypes.c_float(0.2), ctypes.c_float(0.02))

    gcs.send(mavlink2.MAVLink_param_set_message(1, 1, b"RATE_RLL_P", 0.75, mavlink2.MAV_PARAM_TYPE_REAL32))
    pv = of(gcs.frames(), "PARAM_VALUE")
    assert len(pv) == 1 and pv[0].param_id == "RATE_RLL_P" and abs(pv[0].param_value - 0.75) < 1e-6
    assert abs(lib.test_get_gain(0, 0) - 0.75) < 1e-6
    assert abs(lib.test_get_gain(0, 1) - 0.2) < 1e-6     # other terms untouched

    gcs.send(mavlink2.MAVLink_param_set_message(1, 1, b"RATE_RLL_P", -3.0, mavlink2.MAV_PARAM_TYPE_REAL32))
    msgs = gcs.frames()
    assert abs(of(msgs, "PARAM_VALUE")[0].param_value - 0.75) < 1e-6   # echo = value in effect
    assert "rejected" in of(msgs, "STATUSTEXT")[0].text

    gcs.send(mavlink2.MAVLink_param_set_message(1, 1, b"NO_SUCH", 1.0, mavlink2.MAV_PARAM_TYPE_REAL32))
    assert gcs.frames() == []                                 # unknown name: silence

    gcs.send(mavlink2.MAVLink_param_set_message(7, 1, b"RATE_RLL_P", 0.9, mavlink2.MAV_PARAM_TYPE_REAL32))
    assert gcs.frames() == []                                 # other system: ignored

    gcs.send(mavlink2.MAVLink_param_request_read_message(1, 1, b"RATE_RLL_D", -1))
    pv = of(gcs.frames(), "PARAM_VALUE")[0]
    assert pv.param_index == 2 and abs(pv.param_value - 0.02) < 1e-6
    gcs.send(mavlink2.MAVLink_param_request_read_message(1, 1, b"", 15))
    assert of(gcs.frames(), "PARAM_VALUE")[0].param_id == "TEL_MODE"


def test_arm_disarm_command():
    gcs = Gcs()
    setup_active(gcs)
    lib.test_set_arm(ARMED)
    before = lib.test_disarm_calls()
    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM,
                                                   0, 0, 0, 0, 0, 0, 0, 0))
    ack = of(gcs.frames(), "COMMAND_ACK")[0]
    assert ack.result == mavlink2.MAV_RESULT_ACCEPTED and ack.target_system == 255
    assert lib.test_disarm_calls() == before + 1

    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM,
                                                   0, 1, 0, 0, 0, 0, 0, 0))
    msgs = gcs.frames()
    assert of(msgs, "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_DENIED
    assert lib.test_disarm_calls() == before + 1

    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_NAV_TAKEOFF,
                                                   0, 0, 0, 0, 0, 0, 0, 10))
    assert of(gcs.frames(), "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_UNSUPPORTED


def test_set_message_interval():
    gcs = Gcs()
    setup_active(gcs)
    tick_range(50_000, 50_002)
    gcs.output()
    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                   mavlink2.MAVLINK_MSG_ID_ATTITUDE, 100_000, 0, 0, 0, 0, 0),
             now=50_002)
    assert of(gcs.frames(), "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_ACCEPTED
    tick_range(50_002, 51_002)
    assert 9 <= len(of(gcs.frames(), "ATTITUDE")) <= 11

    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                   mavlink2.MAVLINK_MSG_ID_HEARTBEAT, -1, 0, 0, 0, 0, 0))
    assert of(gcs.frames(), "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_DENIED

    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                   mavlink2.MAVLINK_MSG_ID_ATTITUDE, 0, 0, 0, 0, 0, 0))
    gcs.frames()
    tick_range(51_002, 52_002)
    assert 49 <= len(of(gcs.frames(), "ATTITUDE")) <= 51   # back to the default


def test_request_message_and_mission_list():
    gcs = Gcs()
    setup_active(gcs)
    gcs.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_REQUEST_MESSAGE, 0,
                                                   mavlink2.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0))
    msgs = gcs.frames()
    assert of(msgs, "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_ACCEPTED
    av = of(msgs, "AUTOPILOT_VERSION")[0]
    assert av.capabilities & mavlink2.MAV_PROTOCOL_CAPABILITY_MAVLINK2

    gcs.send(mavlink2.MAVLink_mission_request_list_message(1, 1, 0))
    mc = of(gcs.frames(), "MISSION_COUNT")[0]
    assert mc.count == 0 and mc.target_system == 255


def test_parser_survives_noise_and_split_frames():
    gcs = Gcs()
    setup_active(gcs)
    frame = bytes(mavlink2.MAVLink_param_request_read_message(1, 1, b"", 0).pack(gcs.enc))
    gcs.send_raw(b"\x00garbage$t1350\n" + frame[:7])   # noise, then half a frame
    gcs.send_raw(frame[7:])
    assert of(gcs.frames(), "PARAM_VALUE")[0].param_index == 0

    # A false start byte (0xFD) inside noise swallows what follows until its
    # CRC fails — the C parser does not backtrack. That costs one frame, and
    # the next one (the GCS retry) must get through.
    gcs.send_raw(b"\xfd\x05\x00\x00" + frame)
    gcs.frames()
    gcs.send_raw(frame)
    assert of(gcs.frames(), "PARAM_VALUE")[0].param_index == 0


def test_gcs_heartbeat_detection():
    gcs = Gcs()
    setup_active(gcs)
    gcs.send(mavlink2.MAVLink_heartbeat_message(mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID,
                                                0, 0, 0, 3), now=60_000)
    assert "GCS connected on USB" in of(gcs.frames(), "STATUSTEXT")[0].text
    gcs.send_raw(b"", now=66_000)
    assert "lost" in of(gcs.frames(), "STATUSTEXT")[0].text


def test_tel_mode_zero_returns_to_csv():
    gcs = Gcs()
    setup_active(gcs)
    gcs.send(mavlink2.MAVLink_param_set_message(1, 1, b"TEL_MODE", 0.0, mavlink2.MAV_PARAM_TYPE_REAL32))
    data = gcs.output()
    assert not lib.Mav_IsActive()
    msgs = gcs.dec.parse_buffer(data[:data.index(b"[MAV]")]) or []
    assert of(msgs, "PARAM_VALUE")[0].param_value == 0.0      # reply goes out first, as MAVLink
    assert data.endswith(b"USB back to CSV telemetry\r\n")     # then plain text again


# ── two links ────────────────────────────────────────────────────────────

def test_radio_link_in_csv_mode():
    """USB in CSV mode: text goes raw to USB and as STATUSTEXT to the radio;
    CSV data lines (Log_Data) never reach the radio."""
    setup_active(usb=False)
    radio = Gcs("radio")
    lib.Log_Print(b"[ARM] ARMED\r\n")
    lib.Log_Data(b"1234,1.0,2.0\r\n")
    usb_text = Gcs("usb").output()
    assert usb_text == b"[ARM] ARMED\r\n1234,1.0,2.0\r\n"
    msgs = radio.frames()
    assert [m.text for m in of(msgs, "STATUSTEXT")] == ["[ARM] ARMED"]

    tick_range(1000, 2000)
    msgs = radio.frames()
    assert len(of(msgs, "HEARTBEAT")) == 1 and 49 <= len(of(msgs, "ATTITUDE")) <= 51
    seqs = [m.get_seq() for m in msgs]
    assert all((b - a) % 256 == 1 for a, b in zip(seqs, seqs[1:]))


def test_links_have_independent_sequences():
    setup_active()
    tick_range(2000, 3000)
    for link in ("usb", "radio"):
        msgs = Gcs(link).frames()
        assert len(of(msgs, "ATTITUDE")) >= 49
        seqs = [m.get_seq() for m in msgs]
        assert all((b - a) % 256 == 1 for a, b in zip(seqs, seqs[1:])), link


def test_replies_go_to_the_asking_link():
    setup_active()
    radio, usb = Gcs("radio"), Gcs("usb")
    radio.send(mavlink2.MAVLink_param_request_read_message(1, 1, b"", 3))
    assert of(radio.frames(), "PARAM_VALUE")[0].param_index == 3
    assert usb.frames() == []

    radio.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_REQUEST_MESSAGE, 0,
                                                     mavlink2.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0))
    assert of(radio.frames(), "AUTOPILOT_VERSION")
    assert usb.frames() == []

    radio.send(mavlink2.MAVLink_param_request_list_message(1, 1))
    tick_range(3000, 3300)
    assert len(of(radio.frames(), "PARAM_VALUE")) == PARAM_COUNT
    assert not of(usb.frames(), "PARAM_VALUE")


def test_param_set_is_echoed_on_every_link():
    setup_active()
    radio, usb = Gcs("radio"), Gcs("usb")
    radio.send(mavlink2.MAVLink_param_set_message(1, 1, b"RATE_YAW_P", 1.7, mavlink2.MAV_PARAM_TYPE_REAL32))
    for g in (radio, usb):
        pv = of(g.frames(), "PARAM_VALUE")
        assert len(pv) == 1 and abs(pv[0].param_value - 1.7) < 1e-6


def test_message_interval_is_per_link():
    setup_active()
    radio, usb = Gcs("radio"), Gcs("usb")
    tick_range(4000, 4002)
    drain()
    radio.send(mavlink2.MAVLink_command_long_message(1, 1, mavlink2.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                                     mavlink2.MAVLINK_MSG_ID_ATTITUDE, 200_000, 0, 0, 0, 0, 0),
               now=4002)
    assert of(radio.frames(), "COMMAND_ACK")[0].result == mavlink2.MAV_RESULT_ACCEPTED
    tick_range(4002, 5002)
    assert 4 <= len(of(radio.frames(), "ATTITUDE")) <= 6     # 5 Hz on the radio
    assert 49 <= len(of(usb.frames(), "ATTITUDE")) <= 51     # USB still 50 Hz


def test_full_radio_drops_whole_frames_only():
    setup_active(usb=False)
    lib.test_set_radio_room(20)                 # smaller than any frame (HEARTBEAT is 21 B)
    tick_range(6000, 6100)
    assert Gcs("radio").output() == b""
    lib.test_set_radio_room(1 << 30)
    tick_range(6100, 7200)
    assert of(Gcs("radio").frames(), "HEARTBEAT")


def test_tel_mode_from_radio_turns_usb_mavlink_on():
    setup_active(usb=False)
    Gcs("radio").send(mavlink2.MAVLink_param_set_message(1, 1, b"TEL_MODE", 1.0,
                                                         mavlink2.MAV_PARAM_TYPE_REAL32))
    assert lib.Mav_IsActive()
    assert of(Gcs("radio").frames(), "PARAM_VALUE")[0].param_value == 1.0


lib.Mav_Init()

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
