#ifndef __MAV_LINK_H__
#define __MAV_LINK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include "arming.h"
#include "imu_service.h"

/*
 * MAVLink v2 ground-station links.
 *
 * Scope: drone <-> PC (QGroundControl, pymavlink). The pilot's RC link stays
 * on the custom nRF24 RcPacket (rc_protocol.h) — MAVLink is not used there.
 *
 * Two links, each its own MAVLink channel (parser, sequence numbers, stream
 * rates, parameter-list cursor):
 *   USB    USART2, the ST-LINK virtual COM port. It carries either the CSV
 *          telemetry + '$' commands (default) or MAVLink, never both:
 *            CSV -> MAVLink   '$M' line command (uart_cmd.c)
 *            MAVLink -> CSV   set parameter TEL_MODE = 0, or reset
 *          The boot mode is FALCON_TELEM in CMake.
 *   radio  USART1 to the WiFi telemetry ESP32 (wifi_telemetry/) or any
 *          serial telemetry radio — always MAVLink. Built when
 *          FALCON_MAV_RADIO is set (needs the nRF24 RC radio; mav_radio.h).
 *
 * Identity: sysid 1, MAV_COMP_ID_AUTOPILOT1, MAV_TYPE_QUADROTOR,
 * MAV_AUTOPILOT_GENERIC. custom_mode = FlightMode_t (0 rate, 1 angle).
 *
 * Streams per link (defaults; MAV_CMD_SET_MESSAGE_INTERVAL changes them for
 * the link it arrives on): HEARTBEAT 1 Hz, SYS_STATUS 1 Hz, ATTITUDE 50 Hz,
 * SERVO_OUTPUT_RAW 10 Hz, RC_CHANNELS 10 Hz. Log_Print/Log_Printf text goes
 * to every link as STATUSTEXT.
 *
 * Handled from a GCS:
 *   PARAM_REQUEST_LIST / PARAM_REQUEST_READ / PARAM_SET  (PID gains, TEL_MODE;
 *       a PARAM_SET is echoed on every link so two GCSs stay in sync)
 *   COMMAND_LONG: COMPONENT_ARM_DISARM (disarm only — arming stays physical),
 *                 SET_MESSAGE_INTERVAL, REQUEST_MESSAGE
 *   MISSION_REQUEST_LIST -> MISSION_COUNT 0 (no missions; keeps QGC happy)
 *
 * Threading: Mav_OnRxByte runs in the USART2 RX interrupt and only fills a
 * ring buffer. Everything else runs in ControlTask, except Mav_SendText,
 * which any task may call through the logger. Frames are packed with
 * interrupts masked (sequence number + CRC, a few microseconds); USB frames
 * leave through the logger queue (LogTask stays USART2's only writer),
 * radio frames through mav_radio.c's TX ring.
 */

#define MAV_SYSID   1u

void Mav_Init(void);

/* true while the USB port (USART2) is in MAVLink mode. */
bool Mav_IsActive(void);
void Mav_SetActive(bool on);

/* One received USART2 byte, from the RX interrupt (MAVLink mode only). */
void Mav_OnRxByte(uint8_t byte);

/* ControlTask, every tick: parse received frames and act on them. */
void Mav_Poll(ArmState_t arm, uint32_t now_ms);

/* ControlTask, every tick (both telemetry modes): send the streams that are
 * due on each MAVLink link. `imu` may be NULL
 * (no sample this tick); `motors` are the four pulses just written. */
void Mav_Tick(uint32_t now_ms, ArmState_t arm, const IMUData *imu,
              const uint16_t motors[4]);

/* Send a log line as STATUSTEXT on every MAVLink link (split into chunks
 * above 50 chars). Trailing CR/LF is dropped. No-op with no link up. Any task. */
void Mav_SendText(const char *text);

#ifdef __cplusplus
}
#endif

#endif /* __MAV_LINK_H__ */
