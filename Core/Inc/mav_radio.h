#ifndef __MAV_RADIO_H__
#define __MAV_RADIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/*
 * Byte transport for the wireless MAVLink link: USART1 (PA9 TX, PA10 RX) to
 * the WiFi telemetry ESP32 (wifi_telemetry/), which forwards it over UDP.
 * Any transparent serial radio works the same way (e.g. a SiK pair).
 *
 * Built only when USART1 is free, i.e. the RC radio is nRF24 (FALCON_MAV_RADIO
 * in CMake). Protocol logic lives in mav_link.c; this file only moves bytes.
 *
 * RX: circular DMA, polled — no per-byte interrupts.
 * TX: a ring buffer drained by interrupt-driven transfers of the largest
 *     contiguous chunk; the TX-complete interrupt starts the next chunk.
 *     MavRadio_Write is callable from any task (it masks interrupts while it
 *     copies into the ring).
 */

#define MAV_RADIO_BAUD  115200u

bool     MavRadio_Init(void);

/* Queue a whole frame. false (frame dropped) if the ring has no room. */
bool     MavRadio_Write(const uint8_t *data, uint16_t len);

/* Copy up to `max` received bytes. Returns the count. ControlTask only. */
uint16_t MavRadio_Read(uint8_t *dst, uint16_t max);

/* From HAL_UART_TxCpltCallback for USART1. */
void     MavRadio_TxComplete(void);

/* ControlTask, every tick: restarts RX/TX if the HAL ever stopped them. */
void     MavRadio_Service(uint32_t now_ms);

/* Frames dropped because the TX ring was full. */
uint32_t MavRadio_TxDrops(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAV_RADIO_H__ */
