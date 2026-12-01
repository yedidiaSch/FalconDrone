#!/usr/bin/env python3
"""
FalconDrone MAVLink ground tool (pymavlink) — the scriptable sibling of
QGroundControl for the USART2 MAVLink link (Core/Src/mav_link.c).

  mav_monitor.py [--port /dev/ttyACM0] [--switch] <command>

  watch                 live attitude / arm state / messages (default)
  params                list all parameters
  get NAME              read one parameter
  set NAME VALUE        write one parameter (e.g. set RATE_RLL_P 0.65)
  disarm                send MAV_CMD_COMPONENT_ARM_DISARM(0)
  rate MSG HZ           set a stream rate (e.g. rate ATTITUDE 10; HZ 0 = default, -1 = off)
  csv                   switch the board back to CSV telemetry (TEL_MODE=0)

--switch first sends '$M' so a board that booted in CSV mode enters MAVLink.
Close QGroundControl first: only one program can open the serial port.
"""
import argparse
import math
import sys
import time

from pymavlink import mavutil

TARGET_SYS, TARGET_COMP = 1, 1


def connect(port, baud, switch):
    m = mavutil.mavlink_connection(port, baud=baud, source_system=255,
                                   source_component=mavutil.mavlink.MAV_COMP_ID_MISSIONPLANNER)
    if switch:
        m.write(b"\n$M\n")
    hb = m.wait_heartbeat(timeout=5)
    if hb is None:
        sys.exit("no HEARTBEAT in 5 s — is the board in MAVLink mode? (try --switch)")
    print(f"connected: sysid {m.target_system} type {hb.type} autopilot {hb.autopilot}")
    return m


def gcs_heartbeat(m):
    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)


def cmd_watch(m):
    last_hb = 0.0
    att = None
    armed = False
    mode = 0
    while True:
        if time.time() - last_hb > 1.0:
            gcs_heartbeat(m)
            last_hb = time.time()
        msg = m.recv_match(blocking=True, timeout=1)
        if msg is None:
            continue
        t = msg.get_type()
        if t == "ATTITUDE":
            att = msg
        elif t == "HEARTBEAT" and msg.get_srcSystem() == TARGET_SYS:
            armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            mode = msg.custom_mode
        elif t == "STATUSTEXT":
            print(f"\n[{msg.severity}] {msg.text}")
        if att is not None and t == "ATTITUDE":
            print(f"\r{'ARMED ' if armed else 'disarm'} {'ANGLE' if mode else 'RATE '} "
                  f"roll {math.degrees(att.roll):+7.1f}  pitch {math.degrees(att.pitch):+7.1f}  "
                  f"rates {math.degrees(att.rollspeed):+7.1f} {math.degrees(att.pitchspeed):+7.1f} "
                  f"{math.degrees(att.yawspeed):+7.1f} deg/s", end="", flush=True)


def cmd_params(m):
    m.mav.param_request_list_send(TARGET_SYS, TARGET_COMP)
    got = {}
    count = None
    deadline = time.time() + 5
    while time.time() < deadline and (count is None or len(got) < count):
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if msg:
            got[msg.param_index] = msg
            count = msg.param_count
    if count is not None:   # the protocol's answer to lost PARAM_VALUEs: ask by index
        for i in range(count):
            if i not in got:
                m.mav.param_request_read_send(TARGET_SYS, TARGET_COMP, b"", i)
                msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
                if msg:
                    got[msg.param_index] = msg
    for i in sorted(got):
        print(f"{i:2d} {got[i].param_id:16s} {got[i].param_value:g}")
    if count is None or len(got) != count:
        sys.exit(f"incomplete: {len(got)}/{count}")


def read_param(m, name):
    m.mav.param_request_read_send(TARGET_SYS, TARGET_COMP, name.encode(), -1)
    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
    if msg is None or msg.param_id != name:
        sys.exit(f"no reply for {name}")
    return msg.param_value


def cmd_set(m, name, value):
    m.mav.param_set_send(TARGET_SYS, TARGET_COMP, name.encode(), value,
                         mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
    deadline = time.time() + 2
    while time.time() < deadline:
        msg = m.recv_match(type=["PARAM_VALUE", "STATUSTEXT"], blocking=True, timeout=1)
        if msg is None:
            continue
        if msg.get_type() == "STATUSTEXT":
            print(msg.text)
        elif msg.param_id == name:
            ok = math.isclose(msg.param_value, value, rel_tol=1e-6)
            print(f"{name} = {msg.param_value:g}" + ("" if ok else "  (REJECTED, value unchanged)"))
            return ok
    sys.exit("no PARAM_VALUE echo")


def command(m, cmd, *params):
    p = list(params) + [0.0] * (7 - len(params))
    m.mav.command_long_send(TARGET_SYS, TARGET_COMP, cmd, 0, *p)
    ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=2)
    if ack is None:
        sys.exit("no COMMAND_ACK")
    name = mavutil.mavlink.enums["MAV_RESULT"][ack.result].name
    print(f"{mavutil.mavlink.enums['MAV_CMD'][cmd].name}: {name}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--switch", action="store_true", help="send $M first (board booted in CSV mode)")
    ap.add_argument("command", nargs="?", default="watch")
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()

    m = connect(a.port, a.baud, a.switch)
    c = a.command
    if c == "watch":
        cmd_watch(m)
    elif c == "params":
        cmd_params(m)
    elif c == "get" and len(a.args) == 1:
        print(f"{a.args[0]} = {read_param(m, a.args[0]):g}")
    elif c == "set" and len(a.args) == 2:
        cmd_set(m, a.args[0], float(a.args[1]))
    elif c == "disarm":
        command(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
    elif c == "rate" and len(a.args) == 2:
        msgid = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{a.args[0].upper()}")
        hz = float(a.args[1])
        interval_us = 0 if hz == 0 else (-1 if hz < 0 else 1e6 / hz)
        command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msgid, interval_us)
    elif c == "csv":
        cmd_set(m, "TEL_MODE", 0.0)
    else:
        ap.error(f"bad command: {c} {' '.join(a.args)}")


if __name__ == "__main__":
    main()
