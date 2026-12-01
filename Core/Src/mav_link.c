#include "mav_link.h"
#include "main.h"
#include "flight_ctrl.h"
#include "logger.h"
#include "rc_service.h"
#include <math.h>
#include <string.h>

/* One channel: we have exactly one MAVLink link (USART2). Each channel costs
 * a mavlink_status_t plus a ~290-byte receive buffer. */
#define MAVLINK_COMM_NUM_BUFFERS 1

/* The generated headers take addresses of packed members in a few helpers;
 * harmless on Cortex-M4 (unaligned access is supported). */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waddress-of-packed-member"
#include "common/mavlink.h"
#pragma GCC diagnostic pop

#define MAV_COMPID      MAV_COMP_ID_AUTOPILOT1
#define MAV_CHAN        MAVLINK_COMM_0

/* Every frame we send must fit one logger queue slot. MAVLink 2 frames are
 * payload + 12 bytes (no signing), and trailing zero bytes are truncated,
 * so the full payload length is the worst case. */
#define FITS(id) (MAVLINK_MSG_ID_##id##_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES <= LOG_MSG_MAX_LEN)
_Static_assert(FITS(HEARTBEAT) && FITS(SYS_STATUS) && FITS(ATTITUDE) &&
               FITS(SERVO_OUTPUT_RAW) && FITS(RC_CHANNELS) && FITS(PARAM_VALUE) &&
               FITS(COMMAND_ACK) && FITS(STATUSTEXT) && FITS(AUTOPILOT_VERSION) &&
               FITS(PROTOCOL_VERSION) && FITS(MISSION_COUNT),
               "a MAVLink frame is larger than a logger slot");

#define DEG2RAD         0.017453292519943295f
#define GAIN_MAX        100.0f   /* PARAM_SET sanity bound for PID gains     */
#define MIN_INTERVAL_MS 20u      /* fastest stream: one per telemetry tick   */
#define GCS_TIMEOUT_MS  5000u    /* no GCS HEARTBEAT this long = GCS gone    */
#define IMU_STALE_MS    100u     /* same as ControlTask's sample timeout     */
#define PARAM_SLOTS_FREE 4u      /* leave this much queue room when streaming params */
#define FW_VERSION      ((1u << 24) | (0u << 16) | (0u << 8) | FIRMWARE_VERSION_TYPE_DEV)

/* ── state ─────────────────────────────────────────────────────────────── */

static volatile uint8_t s_active;
static volatile uint8_t s_restart;   /* re-phase the streams on the next tick */
static uint8_t          s_to_csv;    /* TEL_MODE=0 received: switch after replying */

/* Latest context from Mav_Tick, for REQUEST_MESSAGE replies out of schedule. */
static ArmState_t s_arm = ARM_STATE_DISARMED;
static IMUData    s_imu;
static uint32_t   s_imu_ms;
static uint8_t    s_have_imu;
static uint16_t   s_motors[4];
static uint32_t   s_now_ms;

static uint32_t s_gcs_last_ms;
static uint8_t  s_gcs_seen;

/* RX: ISR -> ControlTask single-producer/single-consumer ring. */
#define RX_RING_SIZE 512u   /* power of two; ~44 ms of 115200 baud */
static uint8_t           s_rx[RX_RING_SIZE];
static volatile uint16_t s_rx_head;   /* written by the ISR only  */
static volatile uint16_t s_rx_tail;   /* written by ControlTask only */
static volatile uint16_t s_rx_overflow;

/* ── streams ───────────────────────────────────────────────────────────── */

typedef struct {
    uint32_t msgid;
    uint16_t default_ms;
    uint16_t interval_ms;   /* 0 = off */
    uint16_t phase_ms;      /* offset so the streams don't all fire on one tick */
    uint32_t next_ms;
} Stream;

static Stream s_streams[] = {
    { MAVLINK_MSG_ID_HEARTBEAT,        1000u, 1000u,   0u, 0u },
    { MAVLINK_MSG_ID_SYS_STATUS,       1000u, 1000u, 500u, 0u },
    { MAVLINK_MSG_ID_ATTITUDE,           20u,   20u,   0u, 0u },
    { MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,  100u,  100u,  10u, 0u },
    { MAVLINK_MSG_ID_RC_CHANNELS,       100u,  100u,  50u, 0u },
};
#define STREAM_COUNT (sizeof(s_streams) / sizeof(s_streams[0]))

/* ── parameters ────────────────────────────────────────────────────────── */

/* 5 PID loops x P/I/D, then TEL_MODE. Order = parameter index. */
#define GAIN_PARAMS  (LOOP_COUNT * 3)
#define PARAM_TEL_MODE GAIN_PARAMS
#define PARAM_COUNT  (GAIN_PARAMS + 1)

static const char *const s_loop_prefix[LOOP_COUNT] = {
    "RATE_RLL", "RATE_PIT", "RATE_YAW", "ANG_RLL", "ANG_PIT"
};
static const char s_term_suffix[3] = { 'P', 'I', 'D' };

static int16_t s_param_next = -1;   /* PARAM_REQUEST_LIST streaming index, -1 idle */

/* ── transmit ──────────────────────────────────────────────────────────── */

/* Packing touches the channel's sequence counter, and any task may log, so
 * pack + serialize run with interrupts masked. That is a struct fill and a
 * CRC over <= 90 bytes — a few microseconds. The queue put happens after. */
static mavlink_message_t s_tx_msg;

static uint32_t tx_begin(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static bool tx_end(uint32_t primask)
{
    LogMessage_t out;
    out.len = mavlink_msg_to_send_buffer((uint8_t *)out.data, &s_tx_msg);
    __set_PRIMASK(primask);
    return Log_Enqueue(&out);
}

static uint8_t base_mode(ArmState_t arm)
{
    uint8_t m = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    if (FlightCtrl_GetMode() == FLIGHT_MODE_ANGLE) m |= MAV_MODE_FLAG_STABILIZE_ENABLED;
    if (arm == ARM_STATE_ARMED)                    m |= MAV_MODE_FLAG_SAFETY_ARMED;
    return m;
}

static bool imu_fresh(void)
{
    return s_have_imu && (s_now_ms - s_imu_ms) <= IMU_STALE_MS;
}

static bool send_heartbeat(void)
{
    uint8_t state = MAV_STATE_STANDBY;
    if (!imu_fresh())                  state = MAV_STATE_CRITICAL;
    else if (s_arm == ARM_STATE_ARMED) state = MAV_STATE_ACTIVE;

    const uint32_t pm = tx_begin();
    mavlink_msg_heartbeat_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                    MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
                                    base_mode(s_arm), (uint32_t)FlightCtrl_GetMode(),
                                    state);
    return tx_end(pm);
}

static bool send_sys_status(void)
{
    const uint32_t present = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                             MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |
                             MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |
                             MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS |
                             MAV_SYS_STATUS_SENSOR_RC_RECEIVER;

    const RcLink *link = RcService_Link();
    uint32_t enabled = MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                       MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL;
    if (FlightCtrl_GetMode() == FLIGHT_MODE_ANGLE) enabled |= MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION;
    if (s_arm == ARM_STATE_ARMED)                  enabled |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    if (RcService_RadioOk())                       enabled |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;

    uint32_t health = MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |
                      MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |
                      MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    if (imu_fresh())                 health |= MAV_SYS_STATUS_SENSOR_3D_GYRO | MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    if (link->state == RC_LINK_UP)   health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;

    /* drop_rate_comm is in c% (0..10000): the RC link's packet loss. */
    const uint16_t drop = (link->state == RC_LINK_UP)
                        ? (uint16_t)((100u - link->link_pct) * 100u) : 10000u;
    const uint16_t errors = (uint16_t)(s_rx_overflow +
                                       mavlink_get_channel_status(MAV_CHAN)->packet_rx_drop_count);

    const uint32_t pm = tx_begin();
    mavlink_msg_sys_status_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                     present, enabled, health,
                                     0u,            /* load: not measured        */
                                     UINT16_MAX,    /* battery voltage: unknown  */
                                     -1, -1,        /* current, remaining: unknown */
                                     drop, errors, 0u, 0u, 0u, 0u,
                                     0u, 0u, 0u);
    return tx_end(pm);
}

static bool send_attitude(void)
{
    if (!imu_fresh()) {
        return true;   /* nothing to report; not a queue failure */
    }
    /* No magnetometer: yaw angle is not estimated, only its rate. */
    const uint32_t pm = tx_begin();
    mavlink_msg_attitude_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                   s_imu.t_ms,
                                   s_imu.roll * DEG2RAD, s_imu.pitch * DEG2RAD, 0.0f,
                                   s_imu.gyro_x * DEG2RAD, s_imu.gyro_y * DEG2RAD,
                                   s_imu.gyro_z * DEG2RAD);
    return tx_end(pm);
}

static bool send_servo_output(void)
{
    const uint32_t pm = tx_begin();
    mavlink_msg_servo_output_raw_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                           s_now_ms * 1000u, 0u,
                                           s_motors[0], s_motors[1], s_motors[2], s_motors[3],
                                           0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    return tx_end(pm);
}

/* RcPacket -> RC_CHANNELS in the usual 1000..2000 us scale, AETR order:
 * 1 roll, 2 pitch, 3 throttle, 4 yaw, 5 ARM switch, 6 ANGLE switch. */
static uint16_t axis_us(int16_t v) { return (uint16_t)(1500 + (int32_t)v * 500 / RC_AXIS_MAX); }
static uint16_t flag_us(uint8_t flags, uint8_t bit) { return (flags & bit) ? 2000u : 1000u; }

static bool send_rc_channels(void)
{
    const RcLink *link = RcService_Link();
    const uint16_t none = UINT16_MAX;
    const uint32_t pm = tx_begin();
    if (link->state == RC_LINK_NONE) {
        mavlink_msg_rc_channels_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                          s_now_ms, 0u,
                                          none, none, none, none, none, none, none, none, none,
                                          none, none, none, none, none, none, none, none, none,
                                          UINT8_MAX);
    } else {
        const RcPacket *p = &link->last;
        const uint16_t thr = (uint16_t)(1000u + (uint32_t)p->throttle * 1000u / RC_THROTTLE_MAX);
        const uint8_t rssi = (link->state == RC_LINK_UP)
                           ? (uint8_t)(link->link_pct * 254u / 100u) : 0u;
        mavlink_msg_rc_channels_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                          s_now_ms, 6u,
                                          axis_us(p->roll), axis_us(p->pitch), thr, axis_us(p->yaw),
                                          flag_us(p->flags, RC_FLAG_ARM),
                                          flag_us(p->flags, RC_FLAG_ANGLE),
                                          none, none, none, none, none, none, none, none, none,
                                          none, none, none, rssi);
    }
    return tx_end(pm);
}

static bool send_autopilot_version(void)
{
    const uint64_t caps = MAV_PROTOCOL_CAPABILITY_MAVLINK2 |
                          MAV_PROTOCOL_CAPABILITY_PARAM_ENCODE_C_CAST;
    const uint64_t uid = ((uint64_t)HAL_GetUIDw1() << 32) | (HAL_GetUIDw0() ^ HAL_GetUIDw2());
    const uint32_t pm = tx_begin();
    mavlink_msg_autopilot_version_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                            caps, FW_VERSION, 0u, 0u, 0u,
                                            NULL, NULL, NULL, 0u, 0u, uid, NULL);
    return tx_end(pm);
}

static bool send_protocol_version(void)
{
    const uint32_t pm = tx_begin();
    mavlink_msg_protocol_version_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                           200u, 200u, 200u, NULL, NULL);
    return tx_end(pm);
}

static bool send_command_ack(const mavlink_message_t *req, uint16_t cmd, uint8_t result)
{
    const uint32_t pm = tx_begin();
    mavlink_msg_command_ack_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                      cmd, result, 0u, 0, req->sysid, req->compid);
    return tx_end(pm);
}

/* Send one message by id (streams and REQUEST_MESSAGE). false = unknown id. */
static bool send_by_id(uint32_t msgid, bool *queued)
{
    bool ok;
    switch (msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:         ok = send_heartbeat();         break;
    case MAVLINK_MSG_ID_SYS_STATUS:        ok = send_sys_status();        break;
    case MAVLINK_MSG_ID_ATTITUDE:          ok = send_attitude();          break;
    case MAVLINK_MSG_ID_SERVO_OUTPUT_RAW:  ok = send_servo_output();      break;
    case MAVLINK_MSG_ID_RC_CHANNELS:       ok = send_rc_channels();       break;
    case MAVLINK_MSG_ID_AUTOPILOT_VERSION: ok = send_autopilot_version(); break;
    case MAVLINK_MSG_ID_PROTOCOL_VERSION:  ok = send_protocol_version();  break;
    default:
        return false;
    }
    if (queued) *queued = ok;
    return true;
}

/* ── STATUSTEXT ────────────────────────────────────────────────────────── */

static uint8_t text_severity(const char *t)
{
    if (strstr(t, "FAIL") || strstr(t, "rror"))  return MAV_SEVERITY_ERROR;
    if (strstr(t, "lost") || strstr(t, "reject") ||
        strstr(t, "WARN") || strstr(t, "DISARM")) return MAV_SEVERITY_WARNING;
    return MAV_SEVERITY_INFO;
}

void Mav_SendText(const char *text)
{
    static uint16_t s_text_id;   /* chunk group id; only touched with IRQs masked */

    size_t len = strlen(text);
    while (len > 0 && (text[len - 1] == '\n' || text[len - 1] == '\r')) {
        len--;
    }
    const uint8_t severity = text_severity(text);
    const size_t chunk = MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN;   /* 50 */

    /* One frame if it fits. Longer lines go out as chunks that share a
     * non-zero id; the receiver joins them in chunk_seq order. A text whose
     * length is an exact multiple of 50 ends with an empty chunk, so the
     * receiver sees the terminating NUL. */
    const bool chunked = len > chunk;
    uint16_t id = 0;
    if (chunked) {
        const uint32_t pm = tx_begin();
        if (++s_text_id == 0) s_text_id = 1;
        id = s_text_id;
        __set_PRIMASK(pm);
    }

    size_t pos = 0;
    uint8_t seq = 0;
    for (;;) {
        char buf[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN];   /* zero-padded, not NUL-terminated when full */
        const size_t n = (len - pos > chunk) ? chunk : (len - pos);
        memset(buf, 0, sizeof(buf));
        memcpy(buf, &text[pos], n);

        const uint32_t pm = tx_begin();
        mavlink_msg_statustext_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                         severity, buf, id, seq);
        (void)tx_end(pm);

        pos += n;
        seq++;
        if (!chunked || n < chunk) {
            break;              /* single frame, or a short (terminated) last chunk */
        }
        /* n == chunk: loop again; if pos == len this sends the empty terminator. */
    }
}

/* ── parameters ────────────────────────────────────────────────────────── */

static void param_name(uint16_t index, char out[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1])
{
    memset(out, 0, MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1);
    if (index < GAIN_PARAMS) {
        const char *p = s_loop_prefix[index / 3];
        const size_t n = strlen(p);
        memcpy(out, p, n);
        out[n]     = '_';
        out[n + 1] = s_term_suffix[index % 3];
    } else {
        memcpy(out, "TEL_MODE", 8);
    }
}

static float param_get(uint16_t index)
{
    if (index < GAIN_PARAMS) {
        const PID_t *pid = FlightCtrl_GetPid((FlightLoop_t)(index / 3));
        switch (index % 3) {
        case 0:  return pid->kp;
        case 1:  return pid->ki;
        default: return pid->kd;
        }
    }
    /* TEL_MODE: a pending switch to CSV already counts as 0, so the
     * PARAM_SET echo reports the value the GCS just set. */
    return (s_active && !s_to_csv) ? 1.0f : 0.0f;
}

/* Returns false (value unchanged) when the value is out of range. */
static bool param_set(uint16_t index, float v)
{
    if (!isfinite(v)) {
        return false;
    }
    if (index < GAIN_PARAMS) {
        if (v < 0.0f || v > GAIN_MAX) {
            return false;
        }
        const FlightLoop_t loop = (FlightLoop_t)(index / 3);
        const PID_t *pid = FlightCtrl_GetPid(loop);
        float k[3] = { pid->kp, pid->ki, pid->kd };
        k[index % 3] = v;
        FlightCtrl_SetGains(loop, k[0], k[1], k[2]);
        return true;
    }
    /* TEL_MODE: 0 = back to CSV (after this reply goes out), 1 = stay. */
    if (v == 0.0f) {
        s_to_csv = 1;
        return true;
    }
    return v == 1.0f;
}

static int param_find(const char *id16)
{
    char want[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1];
    memcpy(want, id16, MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN);
    want[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN] = '\0';
    for (uint16_t i = 0; i < PARAM_COUNT; i++) {
        char name[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1];
        param_name(i, name);
        if (strcmp(want, name) == 0) {
            return (int)i;
        }
    }
    return -1;
}

static bool send_param(uint16_t index)
{
    char name[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1];
    param_name(index, name);
    const float value = param_get(index);
    const uint32_t pm = tx_begin();
    mavlink_msg_param_value_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                      name, value, MAV_PARAM_TYPE_REAL32,
                                      PARAM_COUNT, index);
    return tx_end(pm);
}

/* PARAM_REQUEST_LIST answers with PARAM_COUNT messages. Sending them in one
 * burst would overflow the 16-slot logger queue and drop telemetry, so they
 * trickle out while the queue has room; the GCS re-requests any it misses. */
static void param_stream_step(void)
{
    for (int burst = 0; burst < 2 && s_param_next >= 0; burst++) {
        if (Log_QueueSpace() <= PARAM_SLOTS_FREE) {
            return;
        }
        if (!send_param((uint16_t)s_param_next)) {
            return;
        }
        if (++s_param_next >= PARAM_COUNT) {
            s_param_next = -1;
        }
    }
}

/* ── receive handlers ──────────────────────────────────────────────────── */

static bool for_us(uint8_t sys, uint8_t comp)
{
    return (sys == MAV_SYSID || sys == 0u) &&
           (comp == MAV_COMPID || comp == MAV_COMP_ID_ALL);
}

static void handle_param_set(const mavlink_message_t *msg)
{
    mavlink_param_set_t ps;
    mavlink_msg_param_set_decode(msg, &ps);
    if (!for_us(ps.target_system, ps.target_component)) {
        return;
    }
    const int idx = param_find(ps.param_id);
    if (idx < 0) {
        return;   /* unknown name: the protocol says stay silent */
    }
    if (!param_set((uint16_t)idx, ps.param_value)) {
        char name[MAVLINK_MSG_PARAM_VALUE_FIELD_PARAM_ID_LEN + 1];
        param_name((uint16_t)idx, name);
        Log_Printf("[MAV] %s rejected: out of range\r\n", name);
    }
    /* Always echo the value now in effect — that is the PARAM_SET ACK. */
    (void)send_param((uint16_t)idx);
}

static void handle_param_read(const mavlink_message_t *msg)
{
    mavlink_param_request_read_t pr;
    mavlink_msg_param_request_read_decode(msg, &pr);
    if (!for_us(pr.target_system, pr.target_component)) {
        return;
    }
    const int idx = (pr.param_index >= 0) ? pr.param_index : param_find(pr.param_id);
    if (idx >= 0 && idx < PARAM_COUNT) {
        (void)send_param((uint16_t)idx);
    }
}

static void handle_set_interval(const mavlink_message_t *msg, const mavlink_command_long_t *c)
{
    const uint32_t id = (uint32_t)c->param1;
    const float us = c->param2;
    for (size_t i = 0; i < STREAM_COUNT; i++) {
        Stream *st = &s_streams[i];
        if (st->msgid != id) {
            continue;
        }
        uint16_t ms;
        if (us < 0.0f) {
            if (id == MAVLINK_MSG_ID_HEARTBEAT) {   /* the link depends on it */
                send_command_ack(msg, c->command, MAV_RESULT_DENIED);
                return;
            }
            ms = 0u;
        } else if (us == 0.0f) {
            ms = st->default_ms;
        } else {
            float f = us / 1000.0f;
            if (f < MIN_INTERVAL_MS) f = MIN_INTERVAL_MS;
            if (f > 60000.0f)        f = 60000.0f;
            ms = (uint16_t)f;
        }
        st->interval_ms = ms;
        st->next_ms = s_now_ms + ms;
        send_command_ack(msg, c->command, MAV_RESULT_ACCEPTED);
        return;
    }
    send_command_ack(msg, c->command, MAV_RESULT_DENIED);
}

static void handle_command_long(const mavlink_message_t *msg)
{
    mavlink_command_long_t c;
    mavlink_msg_command_long_decode(msg, &c);
    if (!for_us(c.target_system, c.target_component)) {
        return;
    }

    switch (c.command) {
    case MAV_CMD_COMPONENT_ARM_DISARM:
        if (c.param1 == 0.0f) {
            if (Arming_GetState() != ARM_STATE_DISARMED) {
                Arming_Disarm("GCS command");
            }
            send_command_ack(msg, c.command, MAV_RESULT_ACCEPTED);
        } else {
            /* Deliberate: arming needs the pilot's hands on the controller. */
            send_command_ack(msg, c.command, MAV_RESULT_DENIED);
            Log_Print("[MAV] arm from the RC switch or B1, not the GCS\r\n");
        }
        break;

    case MAV_CMD_SET_MESSAGE_INTERVAL:
        handle_set_interval(msg, &c);
        break;

    case MAV_CMD_REQUEST_MESSAGE: {
        /* ACK first, then the message (the protocol allows either order;
         * this way a GCS waiting on the ACK isn't surprised). */
        const uint32_t id = (uint32_t)c.param1;
        if (id == MAVLINK_MSG_ID_HEARTBEAT || id == MAVLINK_MSG_ID_SYS_STATUS ||
            id == MAVLINK_MSG_ID_ATTITUDE || id == MAVLINK_MSG_ID_SERVO_OUTPUT_RAW ||
            id == MAVLINK_MSG_ID_RC_CHANNELS || id == MAVLINK_MSG_ID_AUTOPILOT_VERSION ||
            id == MAVLINK_MSG_ID_PROTOCOL_VERSION) {
            send_command_ack(msg, c.command, MAV_RESULT_ACCEPTED);
            (void)send_by_id(id, NULL);
        } else {
            send_command_ack(msg, c.command, MAV_RESULT_UNSUPPORTED);
        }
        break;
    }

    default:
        send_command_ack(msg, c.command, MAV_RESULT_UNSUPPORTED);
        break;
    }
}

static void handle_command_int(const mavlink_message_t *msg)
{
    mavlink_command_int_t c;
    mavlink_msg_command_int_decode(msg, &c);
    if (for_us(c.target_system, c.target_component)) {
        send_command_ack(msg, c.command, MAV_RESULT_UNSUPPORTED);
    }
}

static void handle_mission_request_list(const mavlink_message_t *msg)
{
    mavlink_mission_request_list_t r;
    mavlink_msg_mission_request_list_decode(msg, &r);
    if (!for_us(r.target_system, r.target_component)) {
        return;
    }
    /* No mission support: an empty list ends the GCS's download cleanly. */
    const uint32_t pm = tx_begin();
    mavlink_msg_mission_count_pack_chan(MAV_SYSID, MAV_COMPID, MAV_CHAN, &s_tx_msg,
                                        msg->sysid, msg->compid, 0u, r.mission_type, 0u);
    (void)tx_end(pm);
}

static void handle_gcs_heartbeat(const mavlink_message_t *msg, uint32_t now_ms)
{
    mavlink_heartbeat_t hb;
    mavlink_msg_heartbeat_decode(msg, &hb);
    if (hb.type != MAV_TYPE_GCS) {
        return;
    }
    if (!s_gcs_seen) {
        Log_Printf("[MAV] GCS connected (sysid %u)\r\n", (unsigned)msg->sysid);
    }
    s_gcs_seen = 1;
    s_gcs_last_ms = now_ms;
}

static void handle_message(const mavlink_message_t *msg, uint32_t now_ms)
{
    switch (msg->msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:            handle_gcs_heartbeat(msg, now_ms);   break;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST: {
        mavlink_param_request_list_t r;
        mavlink_msg_param_request_list_decode(msg, &r);
        if (for_us(r.target_system, r.target_component)) {
            s_param_next = 0;
        }
        break;
    }
    case MAVLINK_MSG_ID_PARAM_REQUEST_READ:   handle_param_read(msg);              break;
    case MAVLINK_MSG_ID_PARAM_SET:            handle_param_set(msg);               break;
    case MAVLINK_MSG_ID_COMMAND_LONG:         handle_command_long(msg);            break;
    case MAVLINK_MSG_ID_COMMAND_INT:          handle_command_int(msg);             break;
    case MAVLINK_MSG_ID_MISSION_REQUEST_LIST: handle_mission_request_list(msg);    break;
    default:
        break;   /* everything else is ignored, as the protocol expects */
    }
}

/* ── public ────────────────────────────────────────────────────────────── */

void Mav_Init(void)
{
#ifdef FALCON_TELEM_MAVLINK
    Mav_SetActive(true);
#endif
}

bool Mav_IsActive(void)
{
    return s_active != 0u;
}

void Mav_SetActive(bool on)
{
    if (on) {
        s_rx_tail = s_rx_head;   /* drop stale bytes */
        s_param_next = -1;
        s_to_csv = 0;
        s_gcs_seen = 0;
        s_restart = 1;
    }
    s_active = on ? 1u : 0u;
}

void Mav_OnRxByte(uint8_t byte)
{
    const uint16_t head = s_rx_head;
    const uint16_t next = (uint16_t)((head + 1u) & (RX_RING_SIZE - 1u));
    if (next == s_rx_tail) {
        s_rx_overflow++;
        return;
    }
    s_rx[head] = byte;
    __DMB();   /* byte visible before the index */
    s_rx_head = next;
}

void Mav_Poll(ArmState_t arm, uint32_t now_ms)
{
    (void)arm;
    if (!s_active) {
        return;
    }

    uint16_t tail = s_rx_tail;
    const uint16_t head = s_rx_head;
    __DMB();   /* pairs with the ISR's barrier */
    while (tail != head) {
        const uint8_t b = s_rx[tail];
        tail = (uint16_t)((tail + 1u) & (RX_RING_SIZE - 1u));
        mavlink_message_t msg;
        mavlink_status_t status;
        if (mavlink_parse_char(MAV_CHAN, b, &msg, &status)) {
            handle_message(&msg, now_ms);
        }
    }
    s_rx_tail = tail;

    if (s_gcs_seen && (now_ms - s_gcs_last_ms) > GCS_TIMEOUT_MS) {
        s_gcs_seen = 0;
        Log_Print("[MAV] GCS heartbeat lost\r\n");
    }

    if (s_to_csv) {
        /* The PARAM_VALUE reply is already queued ahead of this text. */
        Mav_SetActive(false);
        Log_Print("[MAV] TEL_MODE=0: back to CSV telemetry\r\n");
    }
}

void Mav_Tick(uint32_t now_ms, ArmState_t arm, const IMUData *imu, const uint16_t motors[4])
{
    s_now_ms = now_ms;
    s_arm = arm;
    if (imu) {
        s_imu = *imu;
        s_imu_ms = now_ms;
        s_have_imu = 1;
    }
    memcpy(s_motors, motors, sizeof(s_motors));

    if (!s_active) {
        return;
    }

    if (s_restart) {
        s_restart = 0;
        for (size_t i = 0; i < STREAM_COUNT; i++) {
            s_streams[i].next_ms = now_ms + s_streams[i].phase_ms;
        }
    }

    for (size_t i = 0; i < STREAM_COUNT; i++) {
        Stream *st = &s_streams[i];
        if (st->interval_ms == 0u || (int32_t)(now_ms - st->next_ms) < 0) {
            continue;
        }
        (void)send_by_id(st->msgid, NULL);   /* a full queue just drops this one */
        st->next_ms += st->interval_ms;
        if ((int32_t)(now_ms - st->next_ms) >= 0) {
            st->next_ms = now_ms + st->interval_ms;   /* fell behind (e.g. IMU gap): resync */
        }
    }

    param_stream_step();
}
