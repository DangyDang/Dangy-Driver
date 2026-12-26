/**
 * @file    sim_server.c
 * @brief   Runs the DangyDrv firmware (simulated) in real time on a virtual COM port (pty)
 *          to test the GUI without a board:
 *              ./dangydrv_server            -> prints the path, e.g. /dev/pts/5
 *              python3 gui/main.py          -> select port /dev/pts/5
 *          Option: -x <factor> runs faster than real time (default 1.0)
 */
#define _GNU_SOURCE
#include "sim.h"
#include "app.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <time.h>
#include <errno.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include "rtt.h"

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int main(int argc, char **argv)
{
    double speed = 1.0;
    const char *link = NULL;
    int tcp_port = 0;          /* -t 9090: emulate the OpenOCD "rtt server" */
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-x") && i + 1 < argc) speed = atof(argv[++i]);
        else if (!strcmp(argv[i], "-l") && i + 1 < argc) link = argv[++i];
        else if (!strcmp(argv[i], "-t") && i + 1 < argc) tcp_port = atoi(argv[++i]);
    }

    int m = posix_openpt(O_RDWR | O_NOCTTY);
    if (m < 0 || grantpt(m) || unlockpt(m)) { perror("pty"); return 1; }
    const char *sname = ptsname(m);
    struct termios t;
    int s = open(sname, O_RDWR | O_NOCTTY);         /* keep the slave open so the master does not get EIO */
    tcgetattr(s, &t);
    cfmakeraw(&t);
    tcsetattr(s, TCSANOW, &t);
    fcntl(m, F_SETFL, fcntl(m, F_GETFL) | O_NONBLOCK);
    if (link) { unlink(link); if (symlink(sname, link) == 0) printf("link %s -> %s\n", link, sname); }
    printf("%s\n", sname);
    fflush(stdout);

    int lsock = -1, csock = -1;
    if (tcp_port) {
        lsock = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(lsock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        struct sockaddr_in a = { .sin_family = AF_INET, .sin_port = htons(tcp_port), .sin_addr.s_addr = htonl(0x7F000001) };
        if (bind(lsock, (struct sockaddr *)&a, sizeof a) || listen(lsock, 1)) { perror("tcp"); return 1; }
        fcntl(lsock, F_SETFL, O_NONBLOCK);
        printf("RTT (emulated OpenOCD) at localhost:%d\n", tcp_port);
        fflush(stdout);
    }

    sim_reset_hw(true);
    app_init();

    size_t sent = 0;
    double t0 = now_s();
    double sim_t = 0.0;
    uint8_t buf[4096];
    for (;;) {
        ssize_t n = read(m, buf, sizeof buf);
        if (n > 0) sim_uart_inject(buf, (size_t)n);

        double target = (now_s() - t0) * speed;
        int steps = 0;
        while (sim_t < target && steps < 200) { sim_run_ticks(10); sim_t += 0.001; steps++; }

        if (g_uart_out_n > sent) {
            ssize_t w = write(m, &g_uart_out[sent], g_uart_out_n - sent);
            if (w > 0) sent += (size_t)w;
        }
        if (g_uart_out_n > sizeof g_uart_out - 65536 && sent == g_uart_out_n) { g_uart_out_n = 0; sent = 0; }
        if (lsock >= 0) {
            if (csock < 0) {
                csock = accept(lsock, NULL, NULL);
                if (csock >= 0) fcntl(csock, F_SETFL, O_NONBLOCK);
            }
            if (csock >= 0) {
                ssize_t r = recv(csock, buf, sizeof buf, 0);
                if (r > 0) rtt_host_put(buf, (size_t)r);
                else if (r == 0) { close(csock); csock = -1; }
                size_t g = rtt_host_get(buf, sizeof buf);
                if (g && csock >= 0) send(csock, buf, g, MSG_NOSIGNAL);
            }
        }
        if (sim_t >= target) usleep(500);
    }
}
