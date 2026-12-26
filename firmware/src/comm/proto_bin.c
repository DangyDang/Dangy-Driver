/**
 * @file    proto_bin.c
 * @brief   Binary protocol for the GUI: frame parsing + command execution.
 *          All multi-byte integers are little-endian, floats are IEEE-754 32-bit.
 */
#include "comm.h"
#include "crc.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"
#include <string.h>

enum { S_SYNC1 = 0, S_SYNC2, S_LEN, S_CMD, S_SEQ, S_PAYLOAD, S_CRC_LO, S_CRC_HI };

void pb_reset(pb_parser_t *p) { p->st = S_SYNC1; }
bool pb_idle(const pb_parser_t *p) { return p->st == S_SYNC1; }

bool pb_send(port_t port, uint8_t cmd, uint8_t seq, const void *data, uint8_t len)
{
    uint8_t f[PB_MAX_PAYLOAD + 7];
    if (len > PB_MAX_PAYLOAD) return false;
    f[0] = PB_SYNC1; f[1] = PB_SYNC2; f[2] = len; f[3] = cmd; f[4] = seq;
    if (len) memcpy(&f[5], data, len);
    uint16_t crc = crc16_calc(&f[2], (size_t)len + 3u);
    f[5 + len] = (uint8_t)crc;
    f[6 + len] = (uint8_t)(crc >> 8);
    return port_write(port, f, (size_t)len + 7u) == (size_t)len + 7u;
}

/* ---- packing helpers ----   */
static float    rd_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void     wr_f32(uint8_t *p, float v) { memcpy(p, &v, 4); }
static void     wr_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static void reply(port_t port, uint8_t cmd, uint8_t seq, err_t e, const uint8_t *data, uint8_t len)
{
    uint8_t out[PB_MAX_PAYLOAD];
    out[0] = (uint8_t)e;
    if (len > PB_MAX_PAYLOAD - 1) len = PB_MAX_PAYLOAD - 1;
    if (len) memcpy(&out[1], data, len);
    pb_send(port, (uint8_t)(cmd | 0x80), seq, out, (uint8_t)(len + 1));
}

static err_t set_mode_target(uint8_t mode, bool has_target, float user_target)
{
    if (mode >= MODE_COUNT) return E_BAD_ARG;
    drv_state_t st = fsm_state();
    if (st == ST_CALIB) return E_BAD_STATE;
    if (st == ST_RUN && !control_gains_ok((ctrl_mode_t)mode)) return E_NO_GAINS;
    if ((ctrl_mode_t)mode != control_mode()) control_set_mode((ctrl_mode_t)mode);
    if (has_target) control_set_target(target_from_user((ctrl_mode_t)mode, user_target));
    return E_OK;
}

static void dispatch(port_t port, uint8_t cmd, uint8_t seq, const uint8_t *pl, uint8_t len)
{
    uint8_t out[PB_MAX_PAYLOAD - 1];
    uint8_t olen = 0;
    err_t e = E_OK;

    fsm_host_activity();

    switch (cmd) {
    case BC_PING:
        out[0] = FW_VERSION_MAJOR; out[1] = FW_VERSION_MINOR; out[2] = FW_VERSION_PATCH;
        out[3] = HW_REVISION;
        olen = 4;
        break;

    case BC_GET_STATUS: {
        telemetry_t t;
        telemetry_fill(&t);
        memcpy(out, &t, sizeof t);
        olen = sizeof t;
        break;
    }

    case BC_ENABLE:   e = fsm_enable();  break;
    case BC_DISABLE:  e = fsm_disable(); break;
    case BC_BRAKE:    e = fsm_brake();   break;
    case BC_CLEAR:    e = fsm_clear();   break;
    case BC_HEARTBEAT: break;

    case BC_SET_MODE:
        e = (len >= 1) ? set_mode_target(pl[0], false, 0.0f) : E_BAD_ARG;
        break;
    case BC_SET_TARGET:
        e = (len >= 4) ? set_mode_target((uint8_t)control_mode(), true, rd_f32(pl)) : E_BAD_ARG;
        break;
    case BC_SET_MODE_TARGET:
        e = (len >= 5) ? set_mode_target(pl[0], true, rd_f32(&pl[1])) : E_BAD_ARG;
        break;

    case BC_STREAM:
        if (len >= 2) comm_set_stream(port, rd_u16(pl), false);
        else e = E_BAD_ARG;
        break;

    case BC_ZERO:
        if (fsm_state() == ST_RUN && control_mode() == MODE_POS) { e = E_BAD_STATE; break; }
        encoder_zero();
        control_rezero();
        break;

    case BC_PARAM_GET:
        if (len < 1 || pl[0] >= P_COUNT) { e = E_BAD_ARG; break; }
        out[0] = pl[0]; wr_f32(&out[1], param_get((param_id_t)pl[0])); olen = 5;
        break;

    case BC_PARAM_SET:
        if (len < 5 || pl[0] >= P_COUNT) { e = E_BAD_ARG; break; }
        if (!param_set((param_id_t)pl[0], rd_f32(&pl[1]))) e = E_RANGE;
        out[0] = pl[0]; wr_f32(&out[1], param_get((param_id_t)pl[0])); olen = 5;
        break;

    case BC_PARAM_COUNT:
        out[0] = P_COUNT; olen = 1;
        break;

    case BC_PARAM_INFO: {
        if (len < 1 || pl[0] >= P_COUNT) { e = E_BAD_ARG; break; }
        param_id_t id = (param_id_t)pl[0];
        out[0] = (uint8_t)id;
        wr_f32(&out[1], param_get(id));
        wr_f32(&out[5], param_min(id));
        wr_f32(&out[9], param_max(id));
        size_t nl = strlen(param_name(id));
        if (nl > 32) nl = 32;
        memcpy(&out[13], param_name(id), nl);
        olen = (uint8_t)(13 + nl);
        break;
    }

    case BC_SAVE:
        if (fsm_bridge_active()) { e = E_BAD_STATE; break; }
        e = params_save() ? E_OK : E_FLASH;
        break;

    case BC_DEFAULTS:
        if (fsm_bridge_active()) { e = E_BAD_STATE; break; }
        params_defaults();
        break;

    case BC_REBOOT:
        if (fsm_bridge_active()) { e = E_BAD_STATE; break; }
        reply(port, cmd, seq, E_OK, 0, 0);
        hal_reboot();
        return;

    /* ---------------- auto-PID (GUI only) ---------------- */
    case BC_CAL_BEGIN: e = fsm_calib_begin(); break;
    case BC_CAL_END:   e = (len >= 1) ? fsm_calib_end(pl[0]) : E_BAD_ARG; break;

    case BC_CAL_STEP:
        if (len < 8) { e = E_BAD_ARG; break; }
        e = calib_step(rd_f32(pl), rd_u16(&pl[4]), pl[6], (pl[7] & 1u) != 0);
        break;

    case BC_CAL_MOVE:
        if (len < 8) { e = E_BAD_ARG; break; }
        e = calib_move(rd_f32(pl), rd_u16(&pl[4]), pl[6], (pl[7] & 1u) != 0);
        break;

    case BC_CAL_STATUS: {
        int32_t pc = encoder_counts();
        out[0] = calib_busy() ? 1u : 0u;
        wr_u16(&out[1], calib_count());
        out[3] = calib_sample_ms();
        wr_f32(&out[4], encoder_pos_deg());
        memcpy(&out[8], &pc, 4);
        olen = 12;
        break;
    }

    case BC_CAL_READ: {
        if (len < 3) { e = E_BAD_ARG; break; }
        uint16_t start = rd_u16(pl);
        uint8_t  cnt = pl[2];
        if (cnt > 20) cnt = 20;
        uint16_t n = calib_count();
        if (start >= n) cnt = 0;
        else if ((uint32_t)start + cnt > n) cnt = (uint8_t)(n - start);
        wr_u16(&out[0], start);
        out[2] = cnt;
        for (uint8_t i = 0; i < cnt; i++)
            memcpy(&out[3 + i * sizeof(cal_sample_t)], calib_sample((uint16_t)(start + i)), sizeof(cal_sample_t));
        olen = (uint8_t)(3 + cnt * sizeof(cal_sample_t));
        break;
    }

    default:
        e = E_UNKNOWN_CMD;
        break;
    }
    reply(port, cmd, seq, e, out, olen);
}

void pb_feed(pb_parser_t *p, uint8_t b, port_t port)
{
    switch (p->st) {
    case S_SYNC1:
        if (b == PB_SYNC1) p->st = S_SYNC2;
        break;
    case S_SYNC2:
        p->st = (b == PB_SYNC2) ? S_LEN : ((b == PB_SYNC1) ? S_SYNC2 : S_SYNC1);
        break;
    case S_LEN:
        if (b > PB_MAX_PAYLOAD) { p->st = S_SYNC1; break; }
        p->len = b;
        p->crc = crc16_update(0xFFFF, b);
        p->st = S_CMD;
        break;
    case S_CMD:
        p->cmd = b;
        p->crc = crc16_update(p->crc, b);
        p->st = S_SEQ;
        break;
    case S_SEQ:
        p->seq = b;
        p->crc = crc16_update(p->crc, b);
        p->idx = 0;
        p->st = p->len ? S_PAYLOAD : S_CRC_LO;
        break;
    case S_PAYLOAD:
        p->buf[p->idx++] = b;
        p->crc = crc16_update(p->crc, b);
        if (p->idx >= p->len) p->st = S_CRC_LO;
        break;
    case S_CRC_LO:
        p->crc_lo = b;
        p->st = S_CRC_HI;
        break;
    case S_CRC_HI:
        p->st = S_SYNC1;
        if ((uint16_t)(p->crc_lo | (b << 8)) == p->crc)
            dispatch(port, p->cmd, p->seq, p->buf, p->len);
        break;
    default:
        p->st = S_SYNC1;
        break;
    }
}
