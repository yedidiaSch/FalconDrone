#!/usr/bin/env python3
"""
Software-in-the-loop MAVLink drone: runs the real Core/Src/mav_link.c (built
natively by test_mav_link.build()) in real time and plays the role of the
WiFi telemetry ESP32 too: the FC's radio link (USART1) is bridged to UDP the
same way wifi_telemetry/ does it. QGroundControl or tools/mav_monitor.py can
be tried without hardware.

  ../../venv/bin/python sim_drone.py [--gcs 127.0.0.1:14550]

QGroundControl listens on UDP 14550 by default and connects by itself.
For mav_monitor.py:  ../mav_monitor.py --port udpin:0.0.0.0:14550 params

The attitude is a slow synthetic wobble; gains, disarm, stream rates and
STATUSTEXT behave exactly as on the board (same C code).
"""
import argparse
import math
import socket
import time

import test_mav_link as t   # builds libmavtest.so and loads it


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gcs", default="127.0.0.1:14550", help="ground station UDP host:port")
    a = ap.parse_args()
    host, port = a.gcs.split(":")
    gcs_addr = (host, int(port))

    lib = t.lib
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.setblocking(False)

    for loop, k in enumerate([(0.6, 0.3, 0.02), (0.6, 0.3, 0.02), (1.2, 0.5, 0.0),
                              (4.0, 0.0, 0.0), (4.0, 0.0, 0.0)]):
        lib.FlightCtrl_SetGains(loop, *(t.ctypes.c_float(v) for v in k))
    lib.test_set_link(t.RC_LINK_UP, 98, 0, 0, 0, 0, 0)
    lib.Mav_Init()               # USB stays in CSV mode; the radio link is MAVLink
    lib.Log_Print(b"[SIM] FalconDrone SITL up\r\n")
    print(f"sim drone: sysid 1 -> udp {gcs_addr[0]}:{gcs_addr[1]}  (Ctrl-C to stop)")

    buf = (t.ctypes.c_uint8 * 65536)()
    dec = t.Gcs().dec
    start = time.monotonic()
    now_ms = 0
    while True:
        target = int((time.monotonic() - start) * 1000)
        while now_ms < target:                       # catch up at 500 Hz
            now_ms += 2
            s = now_ms / 1000.0
            roll, pitch = 15 * math.sin(0.5 * s), 8 * math.sin(0.3 * s + 1)
            lib.test_tick(now_ms, 1, roll, pitch,
                          7.5 * math.cos(0.5 * s), 2.4 * math.cos(0.3 * s + 1), 0.0)
        try:
            while True:
                data, addr = sock.recvfrom(4096)
                gcs_addr = addr
                rx = (t.ctypes.c_uint8 * len(data)).from_buffer_copy(data)
                lib.test_radio_rx(rx, len(data), now_ms)
        except BlockingIOError:
            pass
        lib.test_take_output(buf, len(buf))          # USB (CSV text): not simulated
        n = lib.test_take_radio_output(buf, len(buf))
        if n:
            # UDP is datagram based: send whole frames, one per datagram.
            for msg in dec.parse_buffer(bytes(buf[:n])) or []:
                if msg.get_type() != "BAD_DATA":
                    sock.sendto(bytes(msg.get_msgbuf()), gcs_addr)
        time.sleep(0.002)


if __name__ == "__main__":
    main()
