/**
 * @file    proto_text.c
 * @brief   Text commands over UART or CAN. Case-insensitive.
 *          One command per line, terminated by '\n' ('\r' is ignored). Replies "OK ..." / "ERR <CODE>".
 *
 *  HELP
 *  PING
 *  STATUS                       (= GET STATUS)
 *  ENABLE | DISABLE | BRAKE | CLEAR | ZERO | SAVE | DEFAULTS | REBOOT
 *  MODE OPEN|CUR|VEL|POS
 *  SET DUTY <%> | SET CUR <A> | SET VEL <rpm> | SET POS <deg>   (change mode + set value)
 *  SET <value>                  (set the value for the current mode)
 *  GET STATUS|GAINS|CONFIG|<PARAM_NAME>
 *  GAIN CUR|VEL|POS KP|KI|KD <value>
 *  CFG <PARAM_NAME> <value>
 *  STREAM <Hz>                  (0 = off; CSV lines "T,...")
 *  CALIB                        -> ERR CALIB_GUI_ONLY (auto-PID only runs from the GUI)
 */
#include "comm.h"
#include "hal.h"
#include "params.h"
#include "board_config.h"
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

#define MAX_TOK 6

static const char *MODE_NAMES[MODE_COUNT] = { "OPEN", "CUR", "VEL", "POS" };

void pt_reset(pt_parser_t *p) { p->n = 0; p->overflow = false; }

static void ok(port_t port)                { port_printf(port, "OK\r\n"); }
static void err(port_t port, err_t e)      { port_printf(port, "ERR %s\r\n", err_str(e)); }
static void res(port_t port, err_t e)      { if (e == E_OK) ok(port); else err(port, e); }

static bool parse_f(const char *s, float *v)
{
    char *end;
    *v = strtof(s, &end);
    return end != s && *end == 0 && *v == *v;
}

static int mode_from(const char *s)
{
    for (int i = 0; i < MODE_COUNT; i++) if (!strcmp(s, MODE_NAMES[i])) return i;
    if (!strcmp(s, "DUTY")) return MODE_OPEN;
    return -1;
}

static void print_status(port_t port)
{
    telemetry_t t;
    telemetry_fill(&t);
    port_printf(port, "OK STATE=%s MODE=%s POS=%.3f RPM=%.2f I=%.3f DUTY=%.4f TARGET=%.3f",
                fsm_state_str((drv_state_t)t.state), MODE_NAMES[t.mode % MODE_COUNT],
                (double)t.pos_deg, (double)t.vel_rpm, (double)t.current_a,
                (double)t.duty, (double)t.target);
    port_printf(port, " FAULTS=%04X INPOS=%u TUNED=%u\r\n",
                t.faults, (t.flags & 1u) ? 1u : 0u, (t.flags & 2u) ? 1u : 0u);
}

static void print_param(port_t port, param_id_t id)
{
    port_printf(port, "%s=%g\r\n", param_name(id), (double)param_get(id));
}

static err_t set_mode_target(int mode, bool has_v, float user_v)
{
    if (mode < 0 || mode >= MODE_COUNT) return E_BAD_ARG;
    drv_state_t st = fsm_state();
    if (st == ST_CALIB) return E_BAD_STATE;
    if (st == ST_RUN && !control_gains_ok((ctrl_mode_t)mode)) return E_NO_GAINS;
    if ((ctrl_mode_t)mode != control_mode()) control_set_mode((ctrl_mode_t)mode);
    if (has_v) control_set_target(target_from_user((ctrl_mode_t)mode, user_v));
    return E_OK;
}

static void handle(port_t port, int argc, char **argv)
{
    const char *c = argv[0];
    float v;

    if (!strcmp(c, "HELP")) {
        port_printf(port, "OK cmds: PING STATUS ENABLE DISABLE BRAKE CLEAR ZERO SAVE DEFAULTS REBOOT\r\n");
        port_printf(port, "   MODE <OPEN|CUR|VEL|POS>  SET <DUTY|CUR|VEL|POS> <v>  SET <v>\r\n");
        port_printf(port, "   GET <STATUS|GAINS|CONFIG|param>  GAIN <CUR|VEL|POS> <KP|KI|KD> <v>\r\n");
        port_printf(port, "   CFG <param> <v>  STREAM <Hz>   (units: DUTY %%, CUR A, VEL rpm, POS deg)\r\n");
        return;
    }
    if (!strcmp(c, "PING")) {
        port_printf(port, "OK DangyDrv fw %d.%d.%d hw %d\r\n",
                    FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, HW_REVISION);
        return;
    }
    if (!strcmp(c, "STATUS"))   { print_status(port); return; }
    if (!strcmp(c, "ENABLE"))   { res(port, fsm_enable());  return; }
    if (!strcmp(c, "DISABLE"))  { res(port, fsm_disable()); return; }
    if (!strcmp(c, "BRAKE"))    { res(port, fsm_brake());   return; }
    if (!strcmp(c, "CLEAR"))    { res(port, fsm_clear());   return; }
    if (!strcmp(c, "CALIB"))    { err(port, E_CALIB_GUI_ONLY); return; }

    if (!strcmp(c, "ZERO")) {
        if (fsm_state() == ST_RUN && control_mode() == MODE_POS) { err(port, E_BAD_STATE); return; }
        encoder_zero();
        control_rezero();
        ok(port);
        return;
    }
    if (!strcmp(c, "SAVE")) {
        if (fsm_bridge_active()) { err(port, E_BAD_STATE); return; }
        res(port, params_save() ? E_OK : E_FLASH);
        return;
    }
    if (!strcmp(c, "DEFAULTS")) {
        if (fsm_bridge_active()) { err(port, E_BAD_STATE); return; }
        params_defaults();
        ok(port);
        return;
    }
    if (!strcmp(c, "REBOOT")) {
        if (fsm_bridge_active()) { err(port, E_BAD_STATE); return; }
        ok(port);
        hal_reboot();
        return;
    }
    if (!strcmp(c, "MODE")) {
        if (argc < 2) { err(port, E_BAD_ARG); return; }
        res(port, set_mode_target(mode_from(argv[1]), false, 0.0f));
        return;
    }
    if (!strcmp(c, "SET")) {
        if (argc == 2 && parse_f(argv[1], &v)) { res(port, set_mode_target(control_mode(), true, v)); return; }
        if (argc < 3 || !parse_f(argv[2], &v)) { err(port, E_BAD_ARG); return; }
        res(port, set_mode_target(mode_from(argv[1]), true, v));
        return;
    }
    if (!strcmp(c, "GET")) {
        if (argc < 2) { err(port, E_BAD_ARG); return; }
        if (!strcmp(argv[1], "STATUS")) { print_status(port); return; }
        if (!strcmp(argv[1], "GAINS")) {
            port_printf(port, "OK\r\n");
            static const param_id_t g[] = { P_CUR_KP, P_CUR_KI, P_VEL_KP, P_VEL_KI,
                                            P_POS_KP, P_POS_KI, P_POS_KD, P_FRICTION,
                                            P_MODEL_K, P_MODEL_TAU, P_TUNED };
            for (unsigned i = 0; i < sizeof g / sizeof g[0]; i++) print_param(port, g[i]);
            return;
        }
        if (!strcmp(argv[1], "CONFIG")) {
            port_printf(port, "OK\r\n");
            for (int i = 0; i < P_COUNT; i++) print_param(port, (param_id_t)i);
            return;
        }
        int id = param_find(argv[1]);
        if (id < 0) { err(port, E_BAD_ARG); return; }
        port_printf(port, "OK ");
        print_param(port, (param_id_t)id);
        return;
    }
    if (!strcmp(c, "GAIN")) {
        if (argc < 4 || !parse_f(argv[3], &v)) { err(port, E_BAD_ARG); return; }
        char name[16];
        strncpy(name, argv[1], 5); name[5] = 0;
        strcat(name, "_");
        strncat(name, argv[2], 3);
        int id = param_find(name);              /* e.g. "VEL_KP" */
        if (id < 0) { err(port, E_BAD_ARG); return; }
        res(port, param_set((param_id_t)id, v) ? E_OK : E_RANGE);
        return;
    }
    if (!strcmp(c, "CFG") || !strcmp(c, "PARAM")) {
        if (argc < 2) { err(port, E_BAD_ARG); return; }
        int id = param_find(argv[1]);
        if (id < 0) { err(port, E_BAD_ARG); return; }
        if (argc < 3) { port_printf(port, "OK "); print_param(port, (param_id_t)id); return; }
        if (!parse_f(argv[2], &v)) { err(port, E_BAD_ARG); return; }
        res(port, param_set((param_id_t)id, v) ? E_OK : E_RANGE);
        return;
    }
    if (!strcmp(c, "STREAM")) {
        if (argc < 2 || !parse_f(argv[1], &v) || v < 0.0f || v > 500.0f) { err(port, E_BAD_ARG); return; }
        comm_set_stream(port, (uint16_t)v, true);
        ok(port);
        return;
    }
    err(port, E_UNKNOWN_CMD);
}

void pt_feed(pt_parser_t *p, uint8_t b, port_t port)
{
    if (b == '\r') return;
    if (b != '\n') {
        if (p->n < PT_LINE_MAX - 1) p->line[p->n++] = (char)toupper(b);
        else p->overflow = true;
        return;
    }
    p->line[p->n] = 0;
    bool overflow = p->overflow;
    p->n = 0;
    p->overflow = false;
    if (overflow) { err(port, E_BAD_ARG); return; }

    char *argv[MAX_TOK];
    int argc = 0;
    char *s = p->line;
    while (*s && argc < MAX_TOK) {
        while (*s == ' ' || *s == '\t') *s++ = 0;
        if (!*s) break;
        argv[argc++] = s;
        while (*s && *s != ' ' && *s != '\t') s++;
    }
    if (argc == 0) return;
    fsm_host_activity();
    handle(port, argc, argv);
}
