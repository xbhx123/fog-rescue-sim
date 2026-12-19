#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp.h"
#include "ctrl_core.h"
#include "osal.h"

static volatile int g_running = 1;

static void handle_sig(int sig) {
    (void)sig;
    g_running = 0;
}

int main(int argc, char **argv) {
    const char *sim_host = "127.0.0.1";
    uint16_t sim_port = 9001;
    const char *link_uri = "tcp://127.0.0.1:9100";

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--sim-host") == 0 && i + 1 < argc) {
            sim_host = argv[++i];
        } else if (strcmp(argv[i], "--sim-port") == 0 && i + 1 < argc) {
            sim_port = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--link") == 0 && i + 1 < argc) {
            link_uri = argv[++i];
        }
    }

    signal(SIGINT, handle_sig);
    signal(SIGTERM, handle_sig);

    bsp_config_t cfg = {
        .sim_host = sim_host,
        .sim_port = sim_port,
        .link_uri = link_uri,
    };
    if (bsp_init(&cfg) != 0) {
        fprintf(stderr, "[ctrl_rtos] bsp_init failed\n");
        return 1;
    }

    printf("[ctrl_rtos] Ready: sim=udp://%s:%u  algo_link=%s (100 Hz)\n",
           sim_host, (unsigned)sim_port, link_uri);
    fflush(stdout);

    ctrl_state_t st;
    ctrl_core_init(&st, osal_now_ms());

    uint8_t rx_buf[256];
    uint8_t telem_buf[160];

    /* 100 Hz portable real-time control loop */
    while (g_running) {
        uint32_t now_ms = osal_now_ms();

        int rn = bsp_link_read(rx_buf, sizeof(rx_buf));
        if (rn > 0) {
            ctrl_core_on_link_bytes(&st, rx_buf, (uint32_t)rn, now_ms);
        }

        bsp_sensors_t sensors;
        bsp_read_sensors(&sensors);

        bsp_actuators_t act;
        uint32_t telem_len = 0U;
        ctrl_core_step(&st, &sensors, now_ms, &act, telem_buf, sizeof(telem_buf), &telem_len);

        bsp_write_actuators(&act);
        if (telem_len > 0U) {
            bsp_link_write(telem_buf, telem_len);
        }

        osal_sleep_ms(10U);
    }

    /* Safe stop on exit */
    bsp_actuators_t stop = {0.0f, 0.0f, CTRL_FLAG_WATCHDOG_ESTOP};
    bsp_write_actuators(&stop);
    bsp_deinit();
    printf("[ctrl_rtos] Shutdown cleanly.\n");
    return 0;
}
