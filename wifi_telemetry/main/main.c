/*
 * FalconDrone WiFi telemetry — an ESP32 on the drone that carries the
 * flight controller's MAVLink radio link (STM32 USART1) over WiFi:
 *
 *   STM32 USART1 ──UART──► ESP32 (WiFi access point) ~~UDP~~► laptop: QGroundControl
 *                ◄────────                            ◄~~~~~~
 *
 * The laptop joins the "FalconDrone" network; QGroundControl listens on UDP
 * 14550 and connects by itself.
 *
 *   UART → UDP  the byte stream is cut into whole MAVLink frames
 *               (mav_split.c) and batched into datagrams (flushed every
 *               10 ms or at ~1 KB). Sent to every ground station heard from
 *               in the last 10 s, or broadcast to port 14550 while none is.
 *   UDP → UART  datagrams are written to the UART as they are; the STM32
 *               parses them.
 *
 * It never makes up MAVLink of its own and does not touch the RC link, so
 * losing this board loses telemetry only, never control.
 */

#include <string.h>
#include "board.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "mav_split.h"
#include "nvs_flash.h"

#define UART_RX_BUF      2048
#define DGRAM_MAX        1400     /* under the 1472-byte UDP payload of one Ethernet frame */
#define DGRAM_FLUSH_AT   1000
#define DGRAM_FLUSH_MS   10
#define MAX_GCS          4
#define GCS_TIMEOUT_MS   10000
#define STATUS_MS        5000

static const char *TAG = "telem";

typedef struct {
    struct sockaddr_in addr;
    TickType_t         last;
    bool               used;
} Gcs;

static int         s_sock = -1;
static Gcs         s_gcs[MAX_GCS];
static portMUX_TYPE s_gcs_mux = portMUX_INITIALIZER_UNLOCKED;

/* Counters for the status line (reset every STATUS_MS). */
static volatile uint32_t s_frames_up, s_bytes_up, s_dgrams_down, s_bytes_down, s_send_fail;

/* ── ground stations ───────────────────────────────────────────────────── */

static void gcs_seen(const struct sockaddr_in *from)
{
    const TickType_t now = xTaskGetTickCount();
    int free_slot = -1, oldest = 0;
    portENTER_CRITICAL(&s_gcs_mux);
    for (int i = 0; i < MAX_GCS; i++) {
        if (s_gcs[i].used && s_gcs[i].addr.sin_addr.s_addr == from->sin_addr.s_addr &&
            s_gcs[i].addr.sin_port == from->sin_port) {
            s_gcs[i].last = now;
            portEXIT_CRITICAL(&s_gcs_mux);
            return;
        }
        if (!s_gcs[i].used && free_slot < 0) free_slot = i;
        if (s_gcs[i].last < s_gcs[oldest].last) oldest = i;
    }
    const int slot = free_slot >= 0 ? free_slot : oldest;
    s_gcs[slot].addr = *from;
    s_gcs[slot].last = now;
    s_gcs[slot].used = true;
    portEXIT_CRITICAL(&s_gcs_mux);

    char ip[16];
    inet_ntoa_r(from->sin_addr, ip, sizeof(ip));
    ESP_LOGI(TAG, "ground station %s:%u", ip, (unsigned)ntohs(from->sin_port));
}

/* Copy the live ground stations out; expire the silent ones. */
static int gcs_list(struct sockaddr_in out[MAX_GCS])
{
    const TickType_t now = xTaskGetTickCount();
    int n = 0;
    portENTER_CRITICAL(&s_gcs_mux);
    for (int i = 0; i < MAX_GCS; i++) {
        if (!s_gcs[i].used) continue;
        if (now - s_gcs[i].last > pdMS_TO_TICKS(GCS_TIMEOUT_MS)) {
            s_gcs[i].used = false;
            continue;
        }
        out[n++] = s_gcs[i].addr;
    }
    portEXIT_CRITICAL(&s_gcs_mux);
    return n;
}

static void send_dgram(const uint8_t *data, size_t len)
{
    struct sockaddr_in to[MAX_GCS];
    int n = gcs_list(to);
    if (n == 0) {
        /* Nobody yet: broadcast on the access point's subnet. QGroundControl
         * hears it on 14550 and answers, and from then on we unicast. */
        to[0].sin_family = AF_INET;
        to[0].sin_port = htons(CONFIG_FALCON_TELEM_GCS_PORT);
        to[0].sin_addr.s_addr = htonl(0xC0A804FFu);   /* 192.168.4.255 */
        n = 1;
    }
    for (int i = 0; i < n; i++) {
        if (sendto(s_sock, data, len, 0, (const struct sockaddr *)&to[i], sizeof(to[i])) < 0) {
            s_send_fail++;
        }
    }
}

/* ── UART → UDP ────────────────────────────────────────────────────────── */

static void uart_to_udp_task(void *arg)
{
    (void)arg;
    static MavSplit split;
    static uint8_t dgram[DGRAM_MAX];
    size_t dlen = 0;
    TickType_t first = 0;
    uint8_t buf[256];

    mav_split_init(&split);
    for (;;) {
        const int n = uart_read_bytes(TELEM_UART, buf, sizeof(buf), pdMS_TO_TICKS(2));
        for (int i = 0; i < n; i++) {
            if (!mav_split_byte(&split, buf[i])) {
                continue;
            }
            if (dlen + split.pos > sizeof(dgram)) {
                send_dgram(dgram, dlen);
                dlen = 0;
            }
            if (dlen == 0) {
                first = xTaskGetTickCount();
            }
            memcpy(&dgram[dlen], split.buf, split.pos);
            dlen += split.pos;
            s_frames_up++;
            s_bytes_up += split.pos;
        }
        if (dlen > 0 && (dlen >= DGRAM_FLUSH_AT ||
                         xTaskGetTickCount() - first >= pdMS_TO_TICKS(DGRAM_FLUSH_MS))) {
            send_dgram(dgram, dlen);
            dlen = 0;
        }

        static TickType_t last_status;
        const TickType_t now = xTaskGetTickCount();
        if (now - last_status >= pdMS_TO_TICKS(STATUS_MS)) {
            last_status = now;
            struct sockaddr_in to[MAX_GCS];
            const int gcs = gcs_list(to);
            const float secs = STATUS_MS / 1000.0f;
            ESP_LOGI(TAG, "fc→air %.0f frames/s %.1f KB/s | air→fc %.0f dgrams/s | gcs %d | "
                          "skipped %lu, send fail %lu%s",
                     s_frames_up / secs, s_bytes_up / secs / 1024.0f, s_dgrams_down / secs, gcs,
                     (unsigned long)split.skipped, (unsigned long)s_send_fail,
                     s_frames_up == 0 ? " — nothing from the STM32: check wiring and its build" : "");
            s_frames_up = s_bytes_up = s_dgrams_down = s_bytes_down = s_send_fail = 0;
        }
    }
}

/* ── UDP → UART ────────────────────────────────────────────────────────── */

static void udp_to_uart_task(void *arg)
{
    (void)arg;
    static uint8_t buf[DGRAM_MAX];
    for (;;) {
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        const int n = recvfrom(s_sock, buf, sizeof(buf), 0, (struct sockaddr *)&from, &flen);
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        gcs_seen(&from);
        uart_write_bytes(TELEM_UART, buf, (size_t)n);
        s_dgrams_down++;
        s_bytes_down += (uint32_t)n;
    }
}

/* ── setup ─────────────────────────────────────────────────────────────── */

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;
    if (id == WIFI_EVENT_AP_STACONNECTED) {
        const wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "laptop joined: " MACSTR, MAC2STR(e->mac));
    } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
        const wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGW(TAG, "laptop left: " MACSTR, MAC2STR(e->mac));
    }
}

static void wifi_start_ap(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();   /* 192.168.4.1/24, DHCP server on */

    const wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL));

    wifi_config_t cfg = { 0 };
    strncpy((char *)cfg.ap.ssid, CONFIG_FALCON_TELEM_SSID, sizeof(cfg.ap.ssid));
    cfg.ap.ssid_len = (uint8_t)strlen(CONFIG_FALCON_TELEM_SSID);
    strncpy((char *)cfg.ap.password, CONFIG_FALCON_TELEM_PASSWORD, sizeof(cfg.ap.password));
    cfg.ap.channel = CONFIG_FALCON_TELEM_CHANNEL;
    cfg.ap.max_connection = MAX_GCS;
    cfg.ap.authmode = strlen(CONFIG_FALCON_TELEM_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    /* Power save adds up to ~100 ms of latency per packet: off. */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

static void udp_start(void)
{
    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    configASSERT(s_sock >= 0);
    const int yes = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_FALCON_TELEM_LOCAL_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    ESP_ERROR_CHECK(bind(s_sock, (struct sockaddr *)&local, sizeof(local)) == 0 ? ESP_OK : ESP_FAIL);
}

static void uart_start(void)
{
    const uart_config_t cfg = {
        .baud_rate  = CONFIG_FALCON_TELEM_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(TELEM_UART, UART_RX_BUF, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(TELEM_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(TELEM_UART, PIN_TELEM_TX, PIN_TELEM_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* Idle-high when the STM32 is unplugged, instead of floating noise. */
    gpio_pullup_en(PIN_TELEM_RX);
}

void app_main(void)
{
    uart_start();
    wifi_start_ap();
    udp_start();

    ESP_LOGI(TAG, "FalconDrone WiFi telemetry up — network \"%s\" (%s), channel %d, "
                  "192.168.4.1:%d → GCS port %d, UART%d TX=%d RX=%d @ %d",
             CONFIG_FALCON_TELEM_SSID,
             strlen(CONFIG_FALCON_TELEM_PASSWORD) >= 8 ? "WPA2" : "open",
             CONFIG_FALCON_TELEM_CHANNEL, CONFIG_FALCON_TELEM_LOCAL_PORT,
             CONFIG_FALCON_TELEM_GCS_PORT, TELEM_UART, PIN_TELEM_TX, PIN_TELEM_RX,
             CONFIG_FALCON_TELEM_UART_BAUD);

    xTaskCreate(udp_to_uart_task, "udp2uart", 4096, NULL, 11, NULL);
    xTaskCreate(uart_to_udp_task, "uart2udp", 4096, NULL, 12, NULL);
}
