#include "uart_cmd.h"
#include "main.h"
#include "flight_ctrl.h"
#include "flight_input.h"
#include "logger.h"
#include "mav_link.h"
#include "rc_service.h"
#include "rc_radio.h"
#include "tuning.h"
#include "watchdog.h"
#include <stdlib.h>
#include <string.h>

#define CMD_MAX_LEN 48u

/* ISR-side line assembly. */
static uint8_t s_in_line;
static char    s_rx_buf[CMD_MAX_LEN];
static uint8_t s_rx_len;

/* Hand-off: the ISR fills s_line then sets s_line_ready; ControlTask copies
 * it out and clears the flag. A line arriving before the previous one was
 * consumed is dropped. */
static char             s_line[CMD_MAX_LEN];
static volatile uint8_t s_line_ready;

void UartCmd_OnRxByte(uint8_t byte)
{
    /* MAVLink mode: every byte belongs to the MAVLink parser. The single-byte
     * shortcuts below must not run — 'd' (0x64) and ' ' (0x20) occur at
     * random inside binary frames and would disarm mid-flight. */
    if (Mav_IsActive()) {
        Mav_OnRxByte(byte);
        return;
    }

    if (!s_in_line) {
        if (byte == '$') {
            s_in_line = 1;
            s_rx_len  = 0;
        } else if (byte == 'd' || byte == ' ') {
            Arming_RequestDisarm();
        }
#ifdef DEBUG
        else if (byte == 'h') {
            Watchdog_RequestTestHang();
        }
#endif
        return;
    }

    if (byte == '\n' || byte == '\r') {
        if (s_rx_len > 0 && !s_line_ready) {
            memcpy(s_line, s_rx_buf, s_rx_len);
            s_line[s_rx_len] = '\0';
            __DMB();   /* line contents visible before the flag */
            s_line_ready = 1;
        }
        s_in_line = 0;
    } else if (s_rx_len < CMD_MAX_LEN - 1u) {
        s_rx_buf[s_rx_len++] = (char)byte;
    } else {
        s_in_line = 0;   /* too long — drop the line */
    }
}

static const char *const s_loop_names[LOOP_COUNT] = { "rr", "rp", "ry", "ar", "ap" };

static const char *link_name(RcLinkState st)
{
    switch (st) {
    case RC_LINK_UP:   return "UP";
    case RC_LINK_LOST: return "LOST";
    default:           return "NONE";
    }
}

static void print_config(void)
{
    float trim_r, trim_p;
    FlightCtrl_GetTrim(&trim_r, &trim_p);
    Log_Printf("[CFG] mode=%s trim r=%.2f p=%.2f\r\n",
               FlightCtrl_GetMode() == FLIGHT_MODE_ANGLE ? "ANGLE" : "RATE",
               trim_r, trim_p);
    for (int i = 0; i < LOOP_COUNT; i++) {
        const PID_t *pid = FlightCtrl_GetPid((FlightLoop_t)i);
        Log_Printf("[CFG] %s kp=%.3f ki=%.3f kd=%.4f\r\n",
                   s_loop_names[i], pid->kp, pid->ki, pid->kd);
    }

    const RcLink *link = RcService_Link();
    Log_Printf("[RC] radio=%s %s link=%s %u%% thr=%u roll=%d pitch=%d flags=0x%02x\r\n",
               RcRadio_Name(), RcService_RadioOk() ? "ok" : "MISSING",
               link_name(link->state), (unsigned)link->link_pct,
               (unsigned)link->last.throttle, (int)link->last.roll,
               (int)link->last.pitch, (unsigned)link->last.flags);
}

static void cmd_throttle(const char *arg, ArmState_t arm)
{
    if (arm != ARM_STATE_ARMED) {
        Log_Print("[CMD] throttle rejected: not armed\r\n");
        return;
    }
    if (RcService_Link()->state == RC_LINK_UP) {
        Log_Print("[CMD] throttle rejected: the controller has the throttle\r\n");
        return;
    }
    char *end;
    const float v = strtof(arg, &end);
    if (end == arg) {
        Log_Print("[CMD] usage: $t1350 | $t+10 | $t-10\r\n");
        return;
    }
    if (arg[0] == '+' || arg[0] == '-') {
        FlightInput_NudgeThrottle(v);
    } else {
        FlightInput_SetThrottle(v);
    }
}

static void cmd_mode(const char *arg, ArmState_t arm)
{
    if (arm != ARM_STATE_DISARMED) {
        Log_Print("[CMD] mode change rejected: disarm first\r\n");
        return;
    }
    if (RcService_Link()->state == RC_LINK_UP) {
        Log_Print("[CMD] mode change rejected: the controller's mode switch sets it\r\n");
        return;
    }
    if (arg[0] == '0') {
        FlightCtrl_SetMode(FLIGHT_MODE_RATE);
    } else if (arg[0] == '1') {
        FlightCtrl_SetMode(FLIGHT_MODE_ANGLE);
    } else {
        Log_Print("[CMD] usage: $m0 (rate) | $m1 (angle)\r\n");
        return;
    }
    Log_Printf("[CMD] mode %s\r\n", arg[0] == '1' ? "ANGLE" : "RATE");
}

static void cmd_gains(const char *arg)
{
    while (*arg == ' ') arg++;

    int loop = -1;
    for (int i = 0; i < LOOP_COUNT; i++) {
        if (strncmp(arg, s_loop_names[i], 2) == 0) {
            loop = i;
            break;
        }
    }

    float k[3];
    const char *p = arg + 2;
    int n = 0;
    while (loop >= 0 && n < 3) {
        char *end;
        k[n] = strtof(p, &end);
        if (end == p) break;
        p = end;
        n++;
    }

    if (loop < 0 || n != 3 || k[0] < 0.0f || k[1] < 0.0f || k[2] < 0.0f) {
        Log_Print("[CMD] usage: $g <rr|rp|ry|ar|ap> kp ki kd\r\n");
        return;
    }
    FlightCtrl_SetGains((FlightLoop_t)loop, k[0], k[1], k[2]);
    Log_Printf("[CMD] %s kp=%.3f ki=%.3f kd=%.4f\r\n",
               s_loop_names[loop], k[0], k[1], k[2]);
}

static FlightAxis_t parse_axis(const char **p)
{
    while (**p == ' ') (*p)++;
    FlightAxis_t axis = FLIGHT_AXIS_NONE;
    switch (**p) {
    case 'r': axis = FLIGHT_AXIS_ROLL;  break;
    case 'p': axis = FLIGHT_AXIS_PITCH; break;
    case 'y': axis = FLIGHT_AXIS_YAW;   break;
    default:  return FLIGHT_AXIS_NONE;
    }
    (*p)++;
    return axis;
}

/* $s <r|p|y> <amp> [step_ms] [reps=3]
 * Default step: 300 ms for a rate response, 800 ms for an angle response. */
static void cmd_step_test(const char *arg, ArmState_t arm, uint32_t now_ms)
{
    const char *p = arg;
    const FlightAxis_t axis = parse_axis(&p);

    char *end;
    const float amp = strtof(p, &end);
    if (axis == FLIGHT_AXIS_NONE || end == p) {
        Log_Print("[TUNE] usage: $s <r|p|y> <amp> [step_ms] [reps]\r\n");
        return;
    }
    p = end;
    unsigned long step_ms = strtoul(p, &end, 10);
    if (end == p) {
        step_ms = (FlightCtrl_GetMode() == FLIGHT_MODE_ANGLE && axis != FLIGHT_AXIS_YAW)
                ? 800u : 300u;
    }
    p = end;
    unsigned long reps = strtoul(p, &end, 10);
    if (end == p) reps = 3;

    if (step_ms > 0xFFFFu) step_ms = 0xFFFFu;   /* rejected by the range check */
    if (reps > 0xFFu)      reps    = 0xFFu;
    Tuning_Start(axis, amp, (uint16_t)step_ms, (uint8_t)reps, arm, now_ms);
}

/* $M: switch USART2 to MAVLink. Back to CSV: parameter TEL_MODE = 0. */
static void cmd_mavlink(void)
{
    Tuning_SetLog(false, FLIGHT_AXIS_NONE);   /* its CSV lines can't go out as MAVLink */
    Log_Print("[MAV] switching to MAVLink v2 (sysid 1). Back to CSV: set TEL_MODE=0 or reset.\r\n");
    Mav_SetActive(true);
}

/* $l1 [r|p|y] / $l0 */
static void cmd_tune_log(const char *arg)
{
    if (arg[0] == '0') {
        Tuning_SetLog(false, FLIGHT_AXIS_NONE);
    } else if (arg[0] == '1') {
        const char *p = &arg[1];
        Tuning_SetLog(true, parse_axis(&p));
    } else {
        Log_Print("[TUNE] usage: $l1 [r|p|y] | $l0\r\n");
    }
}

void UartCmd_Poll(ArmState_t arm, uint32_t now_ms)
{
    if (!s_line_ready) {
        return;
    }
    __DMB();   /* pairs with the barrier in the ISR */
    char line[CMD_MAX_LEN];
    memcpy(line, s_line, sizeof(line));
    s_line_ready = 0;

    switch (line[0]) {
    case 't': cmd_throttle(&line[1], arm); break;
    case 'm': cmd_mode(&line[1], arm);     break;
    case 'g': cmd_gains(&line[1]);         break;
    case 's': cmd_step_test(&line[1], arm, now_ms); break;
    case 'x': Tuning_Abort("stopped from the PC"); break;
    case 'l': cmd_tune_log(&line[1]);      break;
    case 'L':
        if (arm == ARM_STATE_DISARMED) {
            FlightCtrl_StartTrimCapture();
        } else {
            Log_Print("[CMD] trim rejected: disarm first\r\n");
        }
        break;
    case '?': print_config(); break;
    case 'M': cmd_mavlink();  break;
    default:
        Log_Printf("[CMD] unknown: %s\r\n", line);
        break;
    }
}
