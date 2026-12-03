# FalconDrone WiFi Telemetry (ESP32 on the drone)

Carries the flight controller's MAVLink radio link over WiFi, so QGroundControl
on a laptop next to the RC sees the drone in the field: attitude, arm state,
messages, and the PID gains as editable parameters.

```
STM32 USART1 ──UART 115200──► ESP32 (WiFi access point "FalconDrone") ~~UDP~~► laptop: QGroundControl
             ◄───────────────                                         ◄~~~~~~
```

The RC link (nRF24) is separate. Losing this board loses telemetry only, never control.

## Wiring

Same pins as the ESP-NOW bridge (`bridge/`), which this replaces on USART1:

| ESP32 DevKit | ESP32-C3 | STM32 Nucleo |
|---|---|---|
| GPIO17 (TX2) | GPIO7 | PA10 = USART1_RX (Arduino D2) |
| GPIO16 (RX2) | GPIO6 | PA9 = USART1_TX (Arduino D8) |
| GND | GND | GND |
| VIN / 5V | 5V | 5 V from the BEC (not the Nucleo's 3V3: WiFi peaks ~300 mA) |

TX goes to RX and RX to TX; both are 3.3 V logic. D2 and D8 are on the Nucleo's top
Arduino headers, which the carrier board leaves free. On the bench, USB can power the
ESP32, but the GND wire to the Nucleo is still needed.

## STM32 side

Needs the nRF24 RC radio (USART1 is then free). With the default `FALCON_BOARD=CARRIER`
the radio link is built automatically (`FALCON_MAV_RADIO=AUTO`). It always talks MAVLink,
independent of the USB port, which stays in CSV mode unless you send `$M`.

## Build & flash

```bash
cd wifi_telemetry
idf.py set-target esp32       # or esp32c3
idf.py menuconfig             # optional: "FalconDrone WiFi telemetry" (name, password, channel, ports)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Defaults: network `FalconDrone`, password `falcon1234`, channel 1, ESP32 at 192.168.4.1.

## Use it

1. Power the drone. Join the `FalconDrone` WiFi network on the laptop.
2. Open QGroundControl. It listens on UDP 14550 and connects by itself.
   Or from a terminal: `venv/bin/python tools/mav_monitor.py --port udpin:0.0.0.0:14550 watch`

Until a ground station answers, telemetry is broadcast to 192.168.4.255:14550; after
that it is sent only to the stations heard from in the last 10 s (up to 4 at once).

## How it works

- **UART → UDP:** the byte stream is cut into whole MAVLink frames (`main/mav_split.c`,
  host-tested in `tools/mav_host_test/test_mav_split.py`) and batched into datagrams,
  flushed every 10 ms or at ~1 KB. A frame never straddles two datagrams, so one lost
  datagram never corrupts the next.
- **UDP → UART:** datagrams from the ground station are written to the UART as they are.
- WiFi power save is off (it adds up to ~100 ms of latency).
- WiFi channel 1 (2.412 GHz) is far from the nRF24 RC link at 2.508 GHz.

## What the log says

```
I telem: FalconDrone WiFi telemetry up — network "FalconDrone" (WPA2), channel 1, ...
I telem: laptop joined: aa:bb:cc:dd:ee:ff
I telem: ground station 192.168.4.2:14550
I telem: fc→air 73 frames/s 3.0 KB/s | air→fc 1 dgrams/s | gcs 1 | skipped 0, send fail 0
```

`— nothing from the STM32` at the end: check TX↔RX crossing, GND, and that the STM32
was built with the nRF24 radio (`MAVLink radio on USART1: ON` in its CMake output).
