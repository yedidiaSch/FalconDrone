/* Host-test stubs for the firmware modules mav_link.c talks to.
 * Built with mav_link.c into libmavtest.so and driven from test_mav_link.py. */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "logger.h"
#include "mav_link.h"
#include "flight_ctrl.h"
#include "rc_service.h"
#include "arming.h"

/* ── captured UART output ── */
static uint8_t  s_out[1 << 20];
static uint32_t s_out_len;
static uint32_t s_queue_space = 16;
static uint32_t s_enqueued;

bool Log_Enqueue(const LogMessage_t *m)
{
    if (m->len == 0 || m->len > LOG_MSG_MAX_LEN) return false;
    if (s_queue_space == 0) return false;
    memcpy(&s_out[s_out_len], m->data, m->len);
    s_out_len += m->len;
    s_enqueued++;
    return true;
}
uint32_t Log_QueueSpace(void) { return s_queue_space; }

/* Mirrors logger.c: every MAVLink link gets STATUSTEXT, USB gets raw text
 * unless it is in MAVLink mode. */
static bool emit_text(const char *t)
{
    Mav_SendText(t);
    if (Mav_IsActive()) return true;
    size_t n = strlen(t);
    memcpy(&s_out[s_out_len], t, n);
    s_out_len += (uint32_t)n;
    return true;
}
bool Log_Data(const char *fmt, ...)
{
    if (Mav_IsActive()) return false;
    char buf[LOG_MSG_MAX_LEN];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    size_t n = strlen(buf);
    memcpy(&s_out[s_out_len], buf, n);
    s_out_len += (uint32_t)n;
    return true;
}

/* ── radio link transport (mav_radio.h) ── */
static uint8_t  s_radio_out[1 << 20];
static uint32_t s_radio_out_len;
static uint8_t  s_radio_in[1 << 16];
static uint32_t s_radio_in_len, s_radio_in_pos;
static uint32_t s_radio_room = 1u << 30;
static uint32_t s_radio_drops;
bool MavRadio_Init(void) { return true; }
bool MavRadio_Write(const uint8_t *d, uint16_t n)
{
    if (n > s_radio_room) { s_radio_drops++; return false; }
    memcpy(&s_radio_out[s_radio_out_len], d, n);
    s_radio_out_len += n;
    return true;
}
uint16_t MavRadio_Read(uint8_t *dst, uint16_t max)
{
    uint16_t n = 0;
    while (s_radio_in_pos < s_radio_in_len && n < max) dst[n++] = s_radio_in[s_radio_in_pos++];
    return n;
}
void MavRadio_TxComplete(void) {}
void MavRadio_Service(uint32_t now_ms) { (void)now_ms; }
uint32_t MavRadio_TxDrops(void) { return s_radio_drops; }
bool Log_Print(const char *msg) { return emit_text(msg); }
bool Log_Printf(const char *fmt, ...)
{
    char buf[LOG_MSG_MAX_LEN];
    va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof buf, fmt, ap); va_end(ap);
    return emit_text(buf);
}

/* ── flight controller ── */
static PID_t        s_pid[LOOP_COUNT];
static FlightMode_t s_mode = FLIGHT_MODE_RATE;
const PID_t *FlightCtrl_GetPid(FlightLoop_t l) { return &s_pid[l]; }
void FlightCtrl_SetGains(FlightLoop_t l, float kp, float ki, float kd)
{ s_pid[l].kp = kp; s_pid[l].ki = ki; s_pid[l].kd = kd; }
FlightMode_t FlightCtrl_GetMode(void) { return s_mode; }

/* ── arming ── */
static ArmState_t s_arm = ARM_STATE_DISARMED;
static int        s_disarm_calls;
ArmState_t Arming_GetState(void) { return s_arm; }
void Arming_Disarm(const char *reason) { (void)reason; s_arm = ARM_STATE_DISARMED; s_disarm_calls++; }

/* ── radio ── */
static RcLink s_link;
const RcLink *RcService_Link(void) { return &s_link; }
bool RcService_RadioOk(void) { return true; }

uint32_t HAL_GetUIDw0(void) { return 0x11111111u; }
uint32_t HAL_GetUIDw1(void) { return 0x22222222u; }
uint32_t HAL_GetUIDw2(void) { return 0x33333333u; }

/* ── test API (ctypes) ── */
uint32_t test_take_output(uint8_t *dst, uint32_t max)
{
    uint32_t n = s_out_len < max ? s_out_len : max;
    memcpy(dst, s_out, n);
    memmove(s_out, s_out + n, s_out_len - n);
    s_out_len -= n;
    return n;
}
void test_set_queue_space(uint32_t n) { s_queue_space = n; }
uint32_t test_take_radio_output(uint8_t *dst, uint32_t max)
{
    uint32_t n = s_radio_out_len < max ? s_radio_out_len : max;
    memcpy(dst, s_radio_out, n);
    memmove(s_radio_out, s_radio_out + n, s_radio_out_len - n);
    s_radio_out_len -= n;
    return n;
}
void test_set_radio_room(uint32_t n) { s_radio_room = n; }
void test_radio_rx(const uint8_t *b, uint32_t n, uint32_t now)
{
    s_radio_in_len = s_radio_in_pos = 0;
    memcpy(s_radio_in, b, n);
    s_radio_in_len = n;
    Mav_Poll(s_arm, now);
}
void test_set_arm(int a) { s_arm = (ArmState_t)a; }
int  test_disarm_calls(void) { return s_disarm_calls; }
void test_set_mode(int m) { s_mode = (FlightMode_t)m; }
void test_set_link(int state, int pct, int thr, int roll, int pitch, int yaw, int flags)
{
    s_link.state = (RcLinkState)state; s_link.link_pct = (uint8_t)pct;
    s_link.last.throttle = (uint16_t)thr; s_link.last.roll = (int16_t)roll;
    s_link.last.pitch = (int16_t)pitch; s_link.last.yaw = (int16_t)yaw;
    s_link.last.flags = (uint8_t)flags;
}
float test_get_gain(int loop, int term)
{ return term == 0 ? s_pid[loop].kp : term == 1 ? s_pid[loop].ki : s_pid[loop].kd; }
void test_tick(uint32_t now, int have_imu, float roll, float pitch, float gx, float gy, float gz)
{
    IMUData imu = { .t_ms = now, .roll = roll, .pitch = pitch, .gyro_x = gx, .gyro_y = gy, .gyro_z = gz };
    const uint16_t motors[4] = { 1100, 1200, 1300, 1400 };
    Mav_Tick(now, s_arm, have_imu ? &imu : NULL, motors);
}
void test_rx(const uint8_t *b, uint32_t n, uint32_t now)
{
    for (uint32_t i = 0; i < n; i++) Mav_OnRxByte(b[i]);
    Mav_Poll(s_arm, now);
}
