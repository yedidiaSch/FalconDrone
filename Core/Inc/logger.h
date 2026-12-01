/**
 * @file logger.h
 * @brief Non-blocking DMA-based logging system using FreeRTOS Queue.
 * 
 * This module provides a thread-safe, non-blocking logging mechanism
 * that uses a dedicated task to handle UART DMA transmissions.
 * 
 * @author Yedidya Schwartz
 * @date 2026
 */

#ifndef LOGGER_H_
#define LOGGER_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/** Maximum length of a single log message */
#define LOG_MSG_MAX_LEN     128

/** One queue item. The queue is created in freertos.c (CubeMX-generated)
 *  with sizeof(LogMessage_t) — the type name is set in falconDrone.ioc. */
typedef struct {
    char data[LOG_MSG_MAX_LEN];
    uint16_t len;
} LogMessage_t;

/** Number of messages the queue can hold */
#define LOG_QUEUE_SIZE      16

/**
 * @brief Process one message from the queue (called by LogTask).
 * 
 * Blocks until a message is available, then transmits via DMA.
 */
void Log_ProcessQueue(void);

/**
 * @brief Queue a message for transmission (non-blocking).
 * 
 * This function copies the message to the queue and returns immediately.
 * The actual UART transmission happens in a separate low-priority task.
 * 
 * In MAVLink telemetry mode (mav_link.h) the text is sent as STATUSTEXT
 * instead of raw characters.
 *
 * @param msg Null-terminated string to log.
 * @return true if message was queued, false if queue is full.
 */
bool Log_Print(const char* msg);

/**
 * @brief Queue a formatted message (printf-style).
 * 
 * @param fmt Format string (printf-style).
 * @param ... Variable arguments.
 * @return true if message was queued, false if queue is full.
 */
bool Log_Printf(const char* fmt, ...);

/**
 * @brief Queue a prepared message as is (binary-safe, e.g. a MAVLink frame).
 *
 * Bypasses the MAVLink STATUSTEXT routing. Non-blocking.
 *
 * @param msg Message with len bytes of data (1..LOG_MSG_MAX_LEN).
 * @return true if queued, false if the queue is full or len is invalid.
 */
bool Log_Enqueue(const LogMessage_t *msg);

/**
 * @brief Number of free slots in the log queue.
 */
uint32_t Log_QueueSpace(void);

/**
 * @brief Signal that DMA transmission is complete.
 * 
 * Call this from HAL_UART_TxCpltCallback().
 */
void Log_TxComplete(void);

#ifdef __cplusplus
}
#endif

#endif /* LOGGER_H_ */
