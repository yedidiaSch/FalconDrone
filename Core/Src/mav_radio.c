#include "mav_radio.h"
#include "main.h"
#include "usart.h"
#include <string.h>

#define RX_BUF_SIZE   512u    /* ~44 ms at 115200; polled every 2 ms           */
#define TX_RING_SIZE  2048u   /* power of two; ~180 ms of 115200 baud          */
#define TX_STUCK_MS   100u    /* margin past a chunk's wire time before a transfer counts as lost */

static uint8_t  s_rx[RX_BUF_SIZE];
static uint16_t s_rd;

static uint8_t           s_tx[TX_RING_SIZE];
static volatile uint16_t s_tx_head;      /* next free byte                    */
static volatile uint16_t s_tx_tail;      /* first byte not yet sent           */
static volatile uint16_t s_tx_inflight;  /* bytes in the running transfer     */
static volatile uint8_t  s_tx_busy;
static volatile uint32_t s_tx_drops;
static volatile uint32_t s_tx_start_ms;
static uint8_t           s_ok;

static uint32_t lock(void)
{
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
}

static void unlock(uint32_t pm)
{
    __set_PRIMASK(pm);
}

static bool start_rx(void)
{
    s_rd = 0;
    if (HAL_UART_Receive_DMA(&huart1, s_rx, RX_BUF_SIZE) != HAL_OK) {
        return false;
    }
    /* Line noise (ESP32 unplugged or rebooting) must not stop the DMA: HAL
     * aborts reception on any error while EIE/PEIE are set. MAVLink's CRC
     * catches the damage instead. */
    CLEAR_BIT(huart1.Instance->CR3, USART_CR3_EIE);
    CLEAR_BIT(huart1.Instance->CR1, USART_CR1_PEIE);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT | DMA_IT_TC);
    return true;
}

/* Start the next transfer if the UART is idle and bytes are waiting.
 * Task or interrupt context. */
static void kick(void)
{
    const uint32_t pm = lock();
    if (s_tx_busy || s_tx_head == s_tx_tail) {
        unlock(pm);
        return;
    }
    const uint16_t tail = s_tx_tail;
    const uint16_t len = (s_tx_head > tail) ? (uint16_t)(s_tx_head - tail)
                                            : (uint16_t)(TX_RING_SIZE - tail);  /* up to the wrap */
    s_tx_busy = 1;
    s_tx_inflight = len;
    s_tx_start_ms = HAL_GetTick();
    unlock(pm);

    if (HAL_UART_Transmit_IT(&huart1, &s_tx[tail], len) != HAL_OK) {
        s_tx_busy = 0;   /* retried by the next write or MavRadio_Service */
    }
}

bool MavRadio_Init(void)
{
    if (huart1.Init.BaudRate != MAV_RADIO_BAUD) {
        huart1.Init.BaudRate = MAV_RADIO_BAUD;
        if (HAL_UART_Init(&huart1) != HAL_OK) {
            return false;
        }
    }
    s_ok = start_rx();
    return s_ok;
}

bool MavRadio_Write(const uint8_t *data, uint16_t len)
{
    if (!s_ok) {
        return false;
    }
    const uint32_t pm = lock();
    const uint16_t used = (uint16_t)((s_tx_head - s_tx_tail) & (TX_RING_SIZE - 1u));
    if (len > (TX_RING_SIZE - 1u) - used) {
        s_tx_drops++;
        unlock(pm);
        return false;            /* whole frames only: never send half of one */
    }
    uint16_t head = s_tx_head;
    const uint16_t first = (uint16_t)(TX_RING_SIZE - head);
    if (len <= first) {
        memcpy(&s_tx[head], data, len);
    } else {
        memcpy(&s_tx[head], data, first);
        memcpy(&s_tx[0], data + first, (size_t)(len - first));
    }
    s_tx_head = (uint16_t)((head + len) & (TX_RING_SIZE - 1u));
    unlock(pm);

    kick();
    return true;
}

uint16_t MavRadio_Read(uint8_t *dst, uint16_t max)
{
    if (!s_ok) {
        return 0;
    }
    uint16_t wr = (uint16_t)(RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
    if (wr >= RX_BUF_SIZE) {
        wr = 0;
    }
    uint16_t n = 0;
    while (s_rd != wr && n < max) {
        dst[n++] = s_rx[s_rd];
        s_rd = (uint16_t)((s_rd + 1u) % RX_BUF_SIZE);
    }
    return n;
}

void MavRadio_TxComplete(void)
{
    s_tx_tail = (uint16_t)((s_tx_tail + s_tx_inflight) & (TX_RING_SIZE - 1u));
    s_tx_inflight = 0;
    s_tx_busy = 0;
    kick();
}

void MavRadio_Service(uint32_t now_ms)
{
    if (!s_ok) {
        return;
    }
    if (huart1.RxState != HAL_UART_STATE_BUSY_RX) {
        (void)start_rx();
    }
    /* A transfer whose TX-complete never came (a HAL abort): send that
     * chunk again. Its wire time (up to ~180 ms for the whole ring at
     * 115200) plus a margin must pass first. */
    const uint32_t chunk_ms = 1u + (uint32_t)s_tx_inflight * 10000u / MAV_RADIO_BAUD;
    if (s_tx_busy && huart1.gState == HAL_UART_STATE_READY &&
        (now_ms - s_tx_start_ms) > chunk_ms + TX_STUCK_MS) {
        s_tx_busy = 0;
        s_tx_inflight = 0;
    }
    kick();
}

uint32_t MavRadio_TxDrops(void)
{
    return s_tx_drops;
}
