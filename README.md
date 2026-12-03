# FalconDrone - RTOS Based Flight Controller

## Project Overview
FalconDrone is a quadcopter flight controller built from scratch on the **STM32F446RE (Nucleo)**
under **FreeRTOS**, together with its own handheld radio controller (ESP32) and custom PCBs.

**Current phase: hardware bring-up and bench tuning.** The closed-loop controller (rate + angle
modes), arming and failsafes, the radio link and the MAVLink ground link are implemented; the
carrier boards have arrived and gains are being tuned on a tethered rig, props off first.

## System Architecture

```
 ESP32 controller ──nRF24, 10-byte RcPacket, 50 Hz──► STM32F446 (Nucleo + carrier)
 (sticks, ARM/MODE, OLED)  ◄── RcAck (arm, mode, link %) ──    │
                                                               │ ICM-20948 (I2C + DMA, 500 Hz)
 PC: QGroundControl / pymavlink ◄──MAVLink v2, USB──►          │ 4x ESC PWM (400 Hz)
 PC: telemetry.py / tuning tools ◄──CSV, USB (default)──►      │
 Laptop in the field ◄~~WiFi UDP~~ ESP32 ◄──MAVLink, USART1──  ▼
```

FreeRTOS tasks (priority order):

| Task | Rate | Job |
|---|---|---|
| IMUTask (realtime) | 500 Hz | I2C DMA read → complementary filter → 1-slot mailbox |
| ControlTask (high) | 500 Hz, synced to the IMU | radio + arming → angle/rate PIDs → X mixer → ESCs; telemetry |
| LogTask (low) | on demand | drains the log queue to USART2 by DMA (the only UART writer) |
| DefaultTask | 1 Hz | heartbeat LED, reset-cause report |

### Key Features
* **Cascaded control:** ANGLE mode (P angle loop → rate loop) and RATE mode; derivative on
  measurement, integral clamp, I-term held until lift-off throttle (`Core/Src/flight_ctrl.c`).
* **Arming and failsafes:** arm from the controller's ARM switch (or hold B1 2 s) with a
  level/still check and gyro calibration; disarm on radio loss (250 ms), IMU timeout (100 ms),
  tilt > 60°, or pilot-source change (`Core/Src/arming.c`). Independent watchdog.
* **Radio link:** nRF24L01+ on SPI2 by default, or ESP-NOW through an ESP32 bridge on USART1
  (`shared/rc_protocol`, `controller/`, `bridge/`).
* **Non-blocking I/O:** IMU over I2C DMA, logging through a FreeRTOS queue and UART DMA.
* **MAVLink ground links:** QGroundControl / pymavlink on the ST-LINK USB port, and wirelessly
  through a WiFi telemetry ESP32 in the field (below).
* **Tuning workflow:** on-board step tests (`$s`), fast tuning log, and `tools/tune_analyze.py`.

## Hardware Stack
* **MCU:** STM32F446RE (ARM Cortex-M4F @ 180 MHz) on a Nucleo-64
* **Carrier board** (`hardware/carrier`): plugs under the Nucleo — ICM-20948 IMU (1.8 V LDO +
  PCA9306 level shifter, I2C address 0x69), nRF24 socket, ESC/BEC headers, battery sense, buzzer.
  Set the Nucleo's JP5 to E5V to run from the ESC's BEC.
* **RC controller** (`hardware/rc_carrier` + `controller/`): ESP32 DevKit, nRF24, OLED, two
  joysticks. Further designs: full custom FC (`hardware/flight_controller`), integrated controller
  (`hardware/controller`), RC power board (`hardware/rc_power`), 3D-printed cases (`hardware/enclosure`).
* **Frame:** F450 · **Motors:** A2212 1000KV · **ESCs:** 30A · **Battery:** 3S LiPo 2200 mAh

Board selection: `-DFALCON_BOARD=CARRIER` (default: ICM-20948 + nRF24) or `BREADBOARD`
(MPU-6050 + ESP-NOW bridge).

## Software Stack
* **Language:** C / C++ · **OS:** FreeRTOS (CMSIS-RTOS2) · **HAL:** STM32Cube
* **Build:** CMake presets + GNU Arm toolchain; ESP-IDF for the ESP32 firmware
* **PC tools:** Python (`telemetry.py`, `tools/`), QGroundControl

## MAVLink Ground Station Link
The pilot's RC link stays on the custom 10-byte nRF24 packet (`shared/rc_protocol`): small,
low-latency, with its own failsafe. MAVLink v2 (common dialect, vendored in
`Middlewares/Third_Party/mavlink`) is the drone ⇄ ground-station protocol, in
`Core/Src/mav_link.c`, on two links — each its own MAVLink channel with its own sequence
numbers, stream rates and parameter cursor:

* **USB** (USART2, ST-LINK cable) — at the desk.
* **Radio** (USART1 → `wifi_telemetry/` ESP32 → WiFi UDP 14550) — in the field. Join the
  `FalconDrone` WiFi network and QGroundControl connects by itself. Built automatically with
  the nRF24 RC radio (`FALCON_MAV_RADIO=AUTO`); any transparent serial telemetry radio (SiK)
  works on the same pins. See `wifi_telemetry/README.md`.

Both links carry:

* **Streams:** HEARTBEAT 1 Hz, SYS_STATUS 1 Hz, ATTITUDE 50 Hz, SERVO_OUTPUT_RAW 10 Hz,
  RC_CHANNELS 10 Hz; log lines go out as STATUSTEXT. `MAV_CMD_SET_MESSAGE_INTERVAL` changes the
  rate on the link it arrives on.
* **Parameters:** the 15 PID gains (`RATE_RLL_P` … `ANG_PIT_D`) and `TEL_MODE`, all REAL32.
  A change is echoed on every link, so two ground stations stay in sync.
* **Commands:** `COMPONENT_ARM_DISARM` (disarm only; arming stays on the RC switch / B1),
  `SET_MESSAGE_INTERVAL`, `REQUEST_MESSAGE`; an empty mission list for QGroundControl.

The USB port talks either CSV (default; `telemetry.py` and the tuning tools) or MAVLink. Send
`$M` to switch it to MAVLink, set `TEL_MODE=0` to come back, or boot straight into MAVLink with
`-DFALCON_TELEM=MAVLINK`. The radio link is always MAVLink, whatever the USB port does.

```bash
# QGroundControl: connect to /dev/ttyACM0 at 115200 after '$M'. Or from the terminal:
venv/bin/python tools/mav_monitor.py --switch watch
venv/bin/python tools/mav_monitor.py params
venv/bin/python tools/mav_monitor.py set RATE_RLL_P 0.65

# In the field, over the WiFi telemetry ESP32:
venv/bin/python tools/mav_monitor.py --port udpin:0.0.0.0:14550 watch

# Without hardware: the same C code in host tests and a UDP simulator of the WiFi path
cd tools/mav_host_test && ../../venv/bin/python test_mav_link.py && ../../venv/bin/python test_mav_split.py
../../venv/bin/python sim_drone.py        # QGroundControl connects on UDP 14550
```

## CSV Telemetry and Commands
In CSV mode the board streams one line every 20 ms:
`t_ms,roll,pitch,gx,gy,gz,m1,m2,m3,m4,arm,thr,mode,rsp,psp`. `telemetry.py` plots it live and
forwards typed commands: `$t1350` throttle, `$m0`/`$m1` rate/angle, `$g rr 0.6 0 0.02` gains,
`$s r 60` step test, `$?` status, `d` or space to disarm. Full list in `Core/Inc/uart_cmd.h`.

## Setup and Installation

### Prerequisites
* GNU Arm Embedded Toolchain, CMake ≥ 3.22, Ninja
* stlink tools (`st-flash`) or OpenOCD
* STM32CubeMX only to change peripherals (`falconDrone.ioc`)
* Python 3 venv with `pyserial`, `matplotlib`, `pymavlink` for the PC tools

### Building and Flashing
```bash
cmake --preset Debug            # options: -DFALCON_BOARD=CARRIER|BREADBOARD -DFALCON_TELEM=CSV|MAVLINK
                                #          -DFALCON_MAV_RADIO=AUTO|ON|OFF
cmake --build build/Debug
st-flash --reset write build/Debug/falconDrone.bin 0x08000000
venv/bin/python telemetry.py    # live dashboard (CSV mode)
```

ESP32 firmware (`idf.py build flash`): `controller/` (the RC), `wifi_telemetry/` (MAVLink over
WiFi), `bridge/` (ESP-NOW RC link, the alternative to nRF24).

## Status and Next Steps
* Bench validation on the carrier boards: IMU axis signs, mixer yaw signs, motor order.
* Gain tuning on a single-axis rig, then the first tethered hover.
* Battery voltage (PA4) and buzzer (PB0) support on the carrier.
* Better attitude estimation (Madgwick / Kalman), black-box logging.
