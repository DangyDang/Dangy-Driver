/**
 * @file    test_main.c
 * @brief   DangyDrv firmware tests on a motor model (runs on a PC).
 *          Uses the firmware's own core/comm sources, only the HAL is replaced.
 */
#include "sim.h"
#include "app.h"
#include "comm.h"
#include "params.h"
#include "crc.h"
#include "rtt.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

static int s_pass, s_fail;
#define CHECK(cond, ...) do { if (cond) { s_pass++; printf("  PASS  "); } else { s_fail++; printf("  FAIL  "); } \
                              printf(__VA_ARGS__); printf("\n"); } while (0)

static void run_ms(double ms) { sim_run_ticks((uint32_t)(ms * 10.0 + 0.5)); }

/* ---------------- text ---------------- */
static char s_txt[8192];
static const char *txt(const char *cmd)
{
    size_t mark = g_uart_out_n;
    char line[128];
    snprintf(line, sizeof line, "%s\n", cmd);
    sim_uart_inject(line, strlen(line));
    run_ms(5);
    size_t n = g_uart_out_n - mark;
    if (n >= sizeof s_txt) n = sizeof s_txt - 1;
    memcpy(s_txt, &g_uart_out[mark], n);
    s_txt[n] = 0;
    return s_txt;
}

/* ---------------- binary ---------------- */
static uint8_t s_seq;
static uint8_t s_rsp[256];
static int     s_rsp_len;

static int bin(uint8_t cmd, const void *pl, uint8_t len)
{
    uint8_t f[300];
    uint8_t seq = ++s_seq;
    f[0] = 0xAA; f[1] = 0x55; f[2] = len; f[3] = cmd; f[4] = seq;
    if (len) memcpy(&f[5], pl, len);
    uint16_t c = crc16_calc(&f[2], len + 3u);
    f[5 + len] = (uint8_t)c; f[6 + len] = (uint8_t)(c >> 8);
    size_t mark = g_uart_out_n;
    sim_uart_inject(f, len + 7u);
    run_ms(3);
    /* find the reply frame */
    for (size_t i = mark; i + 7 <= g_uart_out_n; i++) {
        uint8_t *p = &g_uart_out[i];
        if (p[0] != 0xAA || p[1] != 0x55) continue;
        uint8_t l = p[2];
        if (i + 7u + l > g_uart_out_n) break;
        uint16_t cc = crc16_calc(&p[2], l + 3u);
        if ((uint8_t)cc != p[5 + l] || (uint8_t)(cc >> 8) != p[6 + l]) continue;
        if (p[3] == (cmd | 0x80) && p[4] == seq) {
            memcpy(s_rsp, &p[5], l);
            s_rsp_len = l;
            return s_rsp[0];                    /* error code */
        }
        i += 6u + l;
    }
    s_rsp_len = 0;
    return -1;
}

static int param_set_bin(param_id_t id, float v)
{
    uint8_t pl[5]; pl[0] = (uint8_t)id; memcpy(&pl[1], &v, 4);
    return bin(BC_PARAM_SET, pl, 5);
}

static int cal_step(float duty, uint16_t ms, uint8_t sms, uint8_t flags)
{
    uint8_t pl[8]; memcpy(pl, &duty, 4); pl[4] = (uint8_t)ms; pl[5] = (uint8_t)(ms >> 8); pl[6] = sms; pl[7] = flags;
    return bin(BC_CAL_STEP, pl, 8);
}

static int cal_move(float deg, uint16_t ms, uint8_t sms, uint8_t flags)
{
    uint8_t pl[8]; memcpy(pl, &deg, 4); pl[4] = (uint8_t)ms; pl[5] = (uint8_t)(ms >> 8); pl[6] = sms; pl[7] = flags;
    return bin(BC_CAL_MOVE, pl, 8);
}

static void cal_wait(void)
{
    for (int k = 0; k < 2000; k++) {
        bin(BC_CAL_STATUS, 0, 0);               /* also the "heartbeat" that keeps CALIB alive */
        if (s_rsp_len >= 13 && s_rsp[1] == 0) return;
        run_ms(50);
    }
}

static int cal_read_all(cal_sample_t *out, int max)
{
    bin(BC_CAL_STATUS, 0, 0);
    uint16_t n = (uint16_t)(s_rsp[2] | (s_rsp[3] << 8));
    int got = 0;
    while (got < n && got < max) {
        uint8_t pl[3] = { (uint8_t)got, (uint8_t)(got >> 8), 20 };
        if (bin(BC_CAL_READ, pl, 3) != 0) break;
        uint8_t cnt = s_rsp[3];
        if (!cnt) break;
        memcpy(&out[got], &s_rsp[4], cnt * sizeof(cal_sample_t));
        got += cnt;
    }
    return got;
}

static telemetry_t status_bin(void)
{
    telemetry_t t; memset(&t, 0, sizeof t);
    if (bin(BC_GET_STATUS, 0, 0) == 0 && s_rsp_len == 1 + (int)sizeof t) memcpy(&t, &s_rsp[1], sizeof t);
    return t;
}

/* ================================================================== */
int main(void)
{
    static cal_sample_t clog[CAL_LOG_MAX];

    printf("== DangyDrv firmware simulation test ==\n");
    sim_reset_hw(true);
    app_init();

    printf("[1] BOOT -> IDLE, measure offset\n");
    run_ms(400);
    CHECK(fsm_state() == ST_IDLE, "state = %s", fsm_state_str(fsm_state()));
    CHECK(strstr(txt("ping"), "OK DangyDrv") != NULL, "PING -> %s", strtok(s_txt, "\r"));
    CHECK(strstr(txt("CALIB"), "ERR CALIB_GUI_ONLY") != NULL, "CALIB text -> %s", strtok(s_txt, "\r"));

    printf("[2] Open loop (OPEN) 50%%\n");
    txt("SET DUTY 50");
    CHECK(strstr(txt("ENABLE"), "OK") != NULL, "ENABLE");
    run_ms(1500);
    telemetry_t t = status_bin();
    double rpm_true = g_plant.w / g_plant.gear * 60.0 / (2 * M_PI);
    CHECK(fabs(t.vel_rpm - rpm_true) < 0.5, "measured speed %.2f rpm, actual %.2f rpm (output shaft)", t.vel_rpm, rpm_true);
    CHECK(fabs(t.current_a - g_plant.i) < 0.05, "measured current %.3f A, actual %.3f A", t.current_a, g_plant.i);
    txt("SET DUTY -50");
    run_ms(1500);
    t = status_bin();
    CHECK(t.vel_rpm < -15.0 && fabs(t.current_a - g_plant.i) < 0.05,
          "reverse: %.2f rpm, measured current %.3f / actual %.3f A", t.vel_rpm, t.current_a, g_plant.i);
    CHECK(strstr(txt("DISABLE"), "OK") != NULL, "DISABLE");
    run_ms(500);

    printf("[3] VEL/POS without gains\n");
    txt("MODE POS");
    CHECK(strstr(txt("ENABLE"), "ERR NO_GAINS") != NULL, "ENABLE without PID gains -> %s", strtok(s_txt, "\r"));
    txt("MODE OPEN");

    printf("[4] Auto-PID (GUI command set): identification\n");
    CHECK(bin(BC_PING, 0, 0) == 0 && s_rsp_len == 5, "binary PING");
    CHECK(bin(BC_CAL_BEGIN, 0, 0) == 0 && fsm_state() == ST_CALIB, "CAL_BEGIN -> CALIB");
    CHECK(cal_step(0.95f, 100, 1, 0) == E_RANGE, "CAL_STEP above CAL_DUTY_MAX is rejected");
    CHECK(cal_step(0.6f, 800, 2, 0) == 0, "CAL_STEP 0.6 / 800 ms");
    cal_wait();
    cal_step(0.0f, 400, 2, 1);
    cal_wait();
    int n = cal_read_all(clog, CAL_LOG_MAX);
    CHECK(n == 600, "read log: %d samples", n);

    /* fit v[k+1] = a v[k] + b u[k]  (Ts = 2 ms) -- normally done by the GUI */
    double Sxx = 0, Sxu = 0, Suu = 0, Sxy = 0, Suy = 0;
    for (int k = 0; k + 1 < n; k++) {
        double x = clog[k].vel, u = clog[k].duty / 10000.0, y = clog[k + 1].vel;
        Sxx += x * x; Sxu += x * u; Suu += u * u; Sxy += x * y; Suy += u * y;
    }
    double det = Sxx * Suu - Sxu * Sxu;
    double a = (Sxy * Suu - Suy * Sxu) / det, b = (Suy * Sxx - Sxy * Sxu) / det;
    double Ts = 0.002;
    double K = b / (1 - a) * 360.0 / 5764.0;       /* deg/s / duty */
    double tau = -Ts / log(a);
    double J = g_plant.J, R = g_plant.R, ke = g_plant.ke;
    double tau_true = J * R / (ke * ke);
    double K_true = g_plant.vbus / ke / g_plant.gear * 180.0 / M_PI;
    printf("        fit: K = %.1f deg/s/duty (theory %.1f), tau = %.4f s (theory %.4f)\n", K, K_true, tau, tau_true);
    CHECK(fabs(K - K_true) / K_true < 0.15 && fabs(tau - tau_true) / tau_true < 0.3, "identified model is plausible");

    printf("[5] Auto-PID: compute PID (multiple pole at -p) and verify 45/90/135/180\n");
    double p = 1.5 / tau;
    float kp = (float)(3 * p * p * tau / K), ki = (float)(p * p * p * tau / K), kd = (float)((3 * p * tau - 1) / K);
    printf("        p = %.1f rad/s -> Kp = %.4f  Ki = %.4f  Kd = %.5f\n", p, kp, ki, kd);
    param_set_bin(P_POS_KP, kp); param_set_bin(P_POS_KI, ki); param_set_bin(P_POS_KD, kd);
    param_set_bin(P_FRICTION, 0.03f);
    param_set_bin(P_POS_IMAX, 0.3f);
    bin(BC_ZERO, 0, 0);
    const float targets[] = { 45.0f, 90.0f, 135.0f, 180.0f, 0.0f };
    for (int k = 0; k < 5; k++) {
        cal_move(targets[k], 1500, 5, 0);
        cal_wait();
        bin(BC_CAL_STATUS, 0, 0);
        int32_t pc; memcpy(&pc, &s_rsp[9], 4);
        double tgt_counts = targets[k] / 360.0 * 5764.0;
        double err_c = pc - tgt_counts;
        n = cal_read_all(clog, CAL_LOG_MAX);
        double peak = 0;
        for (int i = 0; i < n; i++) {
            double over = (clog[i].pos - tgt_counts) * ((targets[k] >= (k ? targets[k-1] : 0)) ? 1 : -1);
            if (over > peak) peak = over;
        }
        CHECK(fabs(err_c) <= 1.0, "%6.1f deg: final = %ld counts (target %.1f), error %.2f counts = %.4f deg, overshoot %.1f counts",
              targets[k], (long)pc, tgt_counts, err_c, err_c * 360.0 / 5764.0, peak);
    }
    CHECK(bin(BC_CAL_END, (uint8_t[]){1}, 1) == 0 && fsm_state() == ST_IDLE, "CAL_END(1) -> IDLE");
    run_ms(20);
    CHECK(param_get(P_TUNED) > 0.5f && sim_led(LED_CALIB), "TUNED = 1, Calib LED on");

    printf("[6] Reboot: load parameters from flash\n");
    sim_reset_hw(false);
    app_init();
    run_ms(400);
    CHECK(params_loaded_from_flash() && param_get(P_TUNED) > 0.5f && fabsf(param_get(P_POS_KP) - kp) < 1e-6f,
          "flash: TUNED=%.0f POS_KP=%.4f", param_get(P_TUNED), param_get(P_POS_KP));
    CHECK(sim_led(LED_CALIB), "Calib LED on after boot");

    printf("[7] POS via text commands\n");
    txt("ZERO");
    txt("SET POS 90");
    CHECK(strstr(txt("ENABLE"), "OK") != NULL, "ENABLE in POS mode");
    run_ms(1500);
    t = status_bin();
    CHECK(fabs(t.pos_deg - 90.0) <= 0.0625 && (t.flags & 1), "angle = %.4f deg, INPOS = %d", t.pos_deg, t.flags & 1);
    txt("STREAM 100");
    size_t mark = g_uart_out_n;
    run_ms(100);
    int lines = 0;
    for (size_t i = mark; i + 1 < g_uart_out_n; i++) if (g_uart_out[i] == 'T' && g_uart_out[i + 1] == ',') lines++;
    CHECK(lines >= 9 && lines <= 11, "STREAM 100 Hz -> %d lines / 100 ms", lines);
    txt("STREAM 0");
    txt("DISABLE");

    printf("[8] Overcurrent protection\n");
    txt("CFG OC_PEAK 1.0");
    txt("SET DUTY 90");
    txt("ENABLE");
    run_ms(50);
    CHECK(fsm_state() == ST_FAULT && (fsm_faults() & F_OC_PEAK) && !sim_bridge_en(), "FAULT OC_PEAK, H-bridge off (faults=%04X)", fsm_faults());
    run_ms(1500);
    txt("CFG OC_PEAK 8");
    CHECK(strstr(txt("CLEAR"), "OK") != NULL && fsm_state() == ST_IDLE, "CLEAR -> IDLE");

    printf("[9] Command loss (CMD_TIMEOUT)\n");
    txt("CFG CMD_TIMEOUT 200");
    txt("SET DUTY 0");
    txt("ENABLE");
    run_ms(400);
    CHECK(fsm_state() == ST_FAULT && (fsm_faults() & F_TIMEOUT), "FAULT TIMEOUT");
    txt("CLEAR");
    txt("CFG CMD_TIMEOUT 0");

    printf("[10] CALIB: GUI silent -> abort\n");
    bin(BC_CAL_BEGIN, 0, 0);
    run_ms(1500);
    CHECK(fsm_state() == ST_IDLE, "CALIB auto-aborted after 1 s without commands -> %s", fsm_state_str(fsm_state()));

    printf("[11] CAN: text commands on 0x281, replies on 0x301\n");
    size_t cmark = g_can_out_n;
    sim_can_inject(0x281, (const uint8_t *)"PING\n", 5);
    run_ms(10);
    char cbuf[256]; size_t cl = 0;
    for (size_t i = cmark; i < g_can_out_n; i++)
        if (g_can_out[i].id == 0x301) { memcpy(&cbuf[cl], g_can_out[i].d, g_can_out[i].len); cl += g_can_out[i].len; }
    cbuf[cl] = 0;
    CHECK(strstr(cbuf, "OK DangyDrv") != NULL, "CAN text: %s", strtok(cbuf, "\r"));
    int hb = 0;
    run_ms(1100);
    for (size_t i = cmark; i < g_can_out_n; i++) if (g_can_out[i].id == 0x701) hb++;
    CHECK(hb >= 2, "heartbeat 0x701: %d frames", hb);

    printf("[12] RTT (over ST-Link): text + binary\n");
    {
        uint8_t ob[2048]; size_t on;
        rtt_host_get(ob, sizeof ob);                       /* discard old data */
        rtt_host_put((const uint8_t *)"PING\n", 5);
        run_ms(5);
        on = rtt_host_get(ob, sizeof ob - 1); ob[on] = 0;
        CHECK(strstr((char *)ob, "OK DangyDrv") != NULL, "RTT text: %s", strtok((char *)ob, "\r"));
        uint8_t f[7] = { 0xAA, 0x55, 0, BC_PING, 7, 0, 0 };
        uint16_t c = crc16_calc(&f[2], 3); f[5] = (uint8_t)c; f[6] = (uint8_t)(c >> 8);
        rtt_host_put(f, 7);
        run_ms(5);
        on = rtt_host_get(ob, sizeof ob);
        CHECK(on == 12 && ob[0] == 0xAA && ob[3] == (BC_PING | 0x80) && ob[4] == 7 && ob[5] == 0,
              "RTT binary: PING -> %zu bytes, fw %d.%d.%d", on, ob[6], ob[7], ob[8]);
        rtt_host_put((const uint8_t *)"STREAM 50\n", 10);
        run_ms(200);
        on = rtt_host_get(ob, sizeof ob - 1); ob[on] = 0;
        int nl = 0; for (size_t i = 0; i + 1 < on; i++) if (ob[i] == 'T' && ob[i + 1] == ',') nl++;
        CHECK(nl >= 9 && nl <= 11, "RTT STREAM 50 Hz -> %d lines / 200 ms", nl);
        rtt_host_put((const uint8_t *)"STREAM 0\n", 9);
        run_ms(5);
    }

    printf("\nRESULT: %d PASS, %d FAIL\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
