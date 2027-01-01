#include "friction_ctrl.h"
#include "telemetry_details.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FRIC_TIMEOUT_MS 100U

volatile friction_cfg_t g_friction_cfg = {
#ifndef MC02_GIMBAL_CALIBRATION
    .enable           = 1U,
#endif
    .feeder_interlock = 1U,
    .dir              = { 1, -1 },
    .target_rpm       = 5800.0f,
    .ramp_up_rpm_s    = 12000.0f,   /* 实测 4000 时升速电流仅 1900/12000；12000 约 0.5 s 到 ready */
    .ramp_down_rpm_s  = 5500.0f,
    .ready_ratio      = 0.88f,
    .ready_hold_ms    = 80U,

    .kp               = 10.0f,
    .ki               = 20.0f,
    .kv_ff            = 0.08f,
    .imax             = 4000.0f,
    .cmd_max          = 12000,
    .brake_max        = 2500,
};

volatile friction_diag_t g_friction_diag;

static uint32_t last_ctrl_ms = 0U;
static uint32_t last_zero_keepalive_ms = 0U;
static uint32_t last_fric_tx_ms = 0U;

static float clampf_f(float v, float lo, float hi)
{
    if (!isfinite(v)) { return 0.0f; }
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static int16_t clamp_i16(float v, int16_t lim)
{
    float flim = (float)lim;
    if (v > flim)  { return lim; }
    if (v < -flim) { return (int16_t)(-lim); }
    return (int16_t)roundf(v);
}

void Friction_Init(void)
{
    memset((void *)&g_friction_diag, 0, sizeof(g_friction_diag));
    g_friction_diag.fault  = "NONE";
    last_ctrl_ms           = 0U;
    last_zero_keepalive_ms = 0U;
    last_fric_tx_ms        = 0U;
}

void Friction_OnCanRx(uint32_t std_id, const uint8_t data[8], uint32_t now_ms)
{
    unsigned idx;
    if (std_id == FRIC_RX_ID_0) {
        idx = 0U;
    } else if (std_id == FRIC_RX_ID_1) {
        idx = 1U;
    } else {
        return;
    }

    /*820R反馈帧仅前四字节有效*/
    uint16_t ang = (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
    if (ang >= 8192U) {
        ++g_v4_details.bus[1].rx_errors;
        return;
    }
    int16_t rpm = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);

    g_friction_diag.angle[idx] = ang;
    g_friction_diag.rpm[idx]   = rpm;

    if (g_friction_diag.rx_frames[idx] == 0U || (now_ms - g_friction_diag.last_rx_ms[idx]) >= 20U) {
        g_friction_diag.rpm_lpf[idx] = (float)rpm;
    } else {
        g_friction_diag.rpm_lpf[idx] += 0.25f * ((float)rpm - g_friction_diag.rpm_lpf[idx]);
    }
    g_friction_diag.last_rx_ms[idx] = now_ms;
    g_friction_diag.rx_frames[idx]++;
    g_friction_diag.online[idx] = 1U;
}

static int send_fric_pair(FDCAN_HandleTypeDef *can2, int16_t cmd0, int16_t cmd1, uint32_t now_ms)
{
    if ((can2->Instance->CCCR & FDCAN_CCCR_INIT) || (can2->Instance->PSR & FDCAN_PSR_BO)) {
        return 0;
    }
    if (can2->Instance->TXBRP & FRIC_TX_BUFFER) {
        if ((now_ms - last_fric_tx_ms) >= 10U) {
            HAL_FDCAN_AbortTxRequest(can2, FRIC_TX_BUFFER);
            ++g_friction_diag.tx_errors;
            ++g_v4_details.bus[1].tx_errors;
        }
        return 0;
    }
    FDCAN_TxHeaderTypeDef tx = {
        .Identifier  = FRIC_TX_ID,
        .IdType      = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength  = FDCAN_DLC_BYTES_8,
        .FDFormat    = FDCAN_CLASSIC_CAN
    };
    uint8_t payload[8] = {
        (uint8_t)((uint16_t)cmd0 >> 8U),
        (uint8_t)((uint16_t)cmd0 & 0xFFU),
        (uint8_t)((uint16_t)cmd1 >> 8U),
        (uint8_t)((uint16_t)cmd1 & 0xFFU),
        0U, 0U, 0U, 0U
    };
    if (HAL_FDCAN_AddMessageToTxBuffer(can2, &tx, payload, FRIC_TX_BUFFER) != HAL_OK ||
        HAL_FDCAN_EnableTxBufferRequest(can2, FRIC_TX_BUFFER) != HAL_OK) {
        g_friction_diag.tx_errors++;
        ++g_v4_details.bus[1].tx_errors;
        return 0;
    }
    ++g_v4_details.bus[1].tx_count;
    last_fric_tx_ms = now_ms;
    return 1;
}

void Friction_Update(FDCAN_HandleTypeDef *can2,
                     uint32_t now_ms,
                     robot_mode_t rmode,
                     int chassis_drive_active,
                     int hard_estop)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        if (g_friction_diag.rx_frames[i] == 0U || (now_ms - g_friction_diag.last_rx_ms[i]) >= FRIC_TIMEOUT_MS) {
            g_friction_diag.online[i] = 0U;
        }
    }

    int both_online = (g_friction_diag.online[0] && g_friction_diag.online[1]);
    g_friction_diag.fault = both_online ? "NONE" : "OFFLINE";

    int inhibited = hard_estop || !g_friction_cfg.enable || !both_online;
    int fire_req  = !inhibited && chassis_drive_active && robot_mode_is_friction(rmode);
    int stop_now  = (!fire_req && g_friction_diag.spinning) ||
                    (inhibited && (g_friction_diag.cmd[0] || g_friction_diag.cmd[1]));

    uint32_t dt_ms = now_ms - last_ctrl_ms;
    if (last_ctrl_ms != 0U && !dt_ms && !stop_now) {
        return;
    }
    if (stop_now && (can2->Instance->TXBRP & FRIC_TX_BUFFER)) {
        HAL_FDCAN_AbortTxRequest(can2, FRIC_TX_BUFFER);
    }
    float dt_s = (last_ctrl_ms == 0U || dt_ms > 20U) ? 0.001f : ((float)dt_ms * 0.001f);
    last_ctrl_ms = now_ms;

    float tgt_mag = 0.0f;
    g_friction_diag.spinning = (uint8_t)fire_req;
    if (inhibited) {
        g_friction_diag.ramp_rpm = 0.0f;
    } else if (fire_req) {
        tgt_mag = clampf_f(g_friction_cfg.target_rpm, 0.0f, 11000.0f);
        float step = clampf_f(g_friction_cfg.ramp_up_rpm_s, 500.0f, 15000.0f) * dt_s;
        if (g_friction_diag.ramp_rpm < tgt_mag) {
            g_friction_diag.ramp_rpm = fminf(tgt_mag, g_friction_diag.ramp_rpm + step);
        } else if (g_friction_diag.ramp_rpm > tgt_mag) {
            g_friction_diag.ramp_rpm = fmaxf(tgt_mag, g_friction_diag.ramp_rpm - step);
        }
    } else {
        float step = clampf_f(g_friction_cfg.ramp_down_rpm_s, 1000.0f, 20000.0f) * dt_s;
        g_friction_diag.ramp_rpm = (g_friction_diag.ramp_rpm > step) ? (g_friction_diag.ramp_rpm - step) : 0.0f;
    }

    int active_brake = (!inhibited && !fire_req &&
                        (g_friction_diag.ramp_rpm > 0.0f ||
                         abs(g_friction_diag.rpm[0]) > 150 ||
                         abs(g_friction_diag.rpm[1]) > 150));
    if (!fire_req && !active_brake) {
        int had_cmd = (g_friction_diag.cmd[0] != 0 || g_friction_diag.cmd[1] != 0);
        g_friction_diag.target_rpm[0]  = 0.0f;
        g_friction_diag.target_rpm[1]  = 0.0f;
        g_friction_diag.integral[0]    = 0.0f;
        g_friction_diag.integral[1]    = 0.0f;
        g_friction_diag.cmd[0]         = 0;
        g_friction_diag.cmd[1]         = 0;
        g_friction_diag.ready_to_fire  = 0U;
        g_friction_diag.ready_since_ms = 0U;
        if ((had_cmd || (both_online && (now_ms - last_zero_keepalive_ms) >= 10U)) &&
            send_fric_pair(can2, 0, 0, now_ms)) {
            last_zero_keepalive_ms = now_ms;
        }
        return;
    }

    int16_t lim = fire_req ? g_friction_cfg.cmd_max : g_friction_cfg.brake_max;
    if (lim < 500)   { lim = 500; }
    if (lim > 16384) { lim = 16384; }

    for (unsigned i = 0U; i < 2U; ++i) {
        float dir = (g_friction_cfg.dir[i] >= 0) ? 1.0f : -1.0f;
        float ref = dir * g_friction_diag.ramp_rpm;
        if (!fire_req) {
            /* 退档时只减速，不加速 */
            ref = dir * clampf_f(dir * g_friction_diag.rpm_lpf[i], 0.0f, g_friction_diag.ramp_rpm);
        }
        g_friction_diag.target_rpm[i] = ref;

        float err   = ref - g_friction_diag.rpm_lpf[i];
        float ff    = fire_req ? (g_friction_cfg.kv_ff * ref) : 0.0f;
        float p_out = g_friction_cfg.kp * err + ff;

        if (fire_req) {
            if (fabsf(p_out + g_friction_diag.integral[i]) < (float)lim ||
                (err * g_friction_diag.integral[i] < 0.0f)) {
                g_friction_diag.integral[i] = clampf_f(
                    g_friction_diag.integral[i] + g_friction_cfg.ki * err * dt_s,
                    -g_friction_cfg.imax,
                    g_friction_cfg.imax);
            }
        } else {
            g_friction_diag.integral[i] = 0.0f;
        }

        g_friction_diag.cmd[i] = clamp_i16(p_out + g_friction_diag.integral[i], lim);
    }

    float rdy_hi = tgt_mag * clampf_f(g_friction_cfg.ready_ratio, 0.50f, 0.98f);
    float rdy_lo = tgt_mag * 0.65f;
    float spd0   = (g_friction_cfg.dir[0] >= 0) ? g_friction_diag.rpm_lpf[0] : -g_friction_diag.rpm_lpf[0];
    float spd1   = (g_friction_cfg.dir[1] >= 0) ? g_friction_diag.rpm_lpf[1] : -g_friction_diag.rpm_lpf[1];
    if (!fire_req || tgt_mag < 1000.0f) {
        g_friction_diag.ready_since_ms = 0U;
        g_friction_diag.ready_to_fire  = 0U;
    } else if (g_friction_diag.ready_to_fire) {
        if (spd0 < rdy_lo || spd1 < rdy_lo) {
            g_friction_diag.ready_since_ms = 0U;
            g_friction_diag.ready_to_fire  = 0U;
        }
    } else {
        if (spd0 >= rdy_hi && spd1 >= rdy_hi) {
            if (g_friction_diag.ready_since_ms == 0U) {
                g_friction_diag.ready_since_ms = now_ms;
            }
            if ((now_ms - g_friction_diag.ready_since_ms) >= g_friction_cfg.ready_hold_ms) {
                g_friction_diag.ready_to_fire = 1U;
            }
        } else {
            g_friction_diag.ready_since_ms = 0U;
        }
    }

    (void)send_fric_pair(can2, g_friction_diag.cmd[0], g_friction_diag.cmd[1], now_ms);
}
