#define _DEFAULT_SOURCE

#include "bsp.h"
#include "osal.h"
#include "proto.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#define HIL_MAGIC 0x4652U
#define HIL_MSG_SENSOR 0x01U
#define HIL_MSG_ACTUATOR 0x02U

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t msg_type;
    uint8_t flags;
    uint32_t seq;
    uint32_t sim_time_ms;
    float wheel_speed_mps;
    float steer_angle_rad;
    float imu_yaw_rate_rad_s;
    float imu_pitch_deg;
    float imu_roll_deg;
    float imu_accel_z_g;
    float tof_ranges_m[BSP_TOF_BEAMS];
    uint16_t crc16;
} hil_sensor_pkt_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t msg_type;
    uint8_t ctrl_flags;
    uint32_t seq;
    uint32_t ctrl_time_ms;
    float target_v_mps;
    float target_steer_rad;
    uint16_t reserved;
    uint16_t crc16;
} hil_actuator_pkt_t;

_Static_assert(sizeof(hil_sensor_pkt_t) == 98, "hil_sensor_pkt_t must be 98 bytes");
_Static_assert(sizeof(hil_actuator_pkt_t) == 24, "hil_actuator_pkt_t must be 24 bytes");

typedef struct {
    int udp_fd;
    struct sockaddr_in sim_addr;
    uint32_t tx_seq;
    bsp_sensors_t latest_sensors;

    int is_serial;
    int listen_fd;
    int client_fd;
    int serial_fd;
} bsp_sim_state_t;

static bsp_sim_state_t g_bsp = {
    .udp_fd = -1,
    .listen_fd = -1,
    .client_fd = -1,
    .serial_fd = -1,
};

static int set_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) return -1;
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static int open_serial_link(const char *path) {
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        perror("open serial link");
        return -1;
    }
    struct termios tio;
    if (tcgetattr(fd, &tio) == 0) {
        cfmakeraw(&tio);
        cfsetispeed(&tio, B115200);
        cfsetospeed(&tio, B115200);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        tcsetattr(fd, TCSANOW, &tio);
    }
    return fd;
}

static int open_tcp_server(const char *host_port) {
    char host[128] = "127.0.0.1";
    int port = 9100;
    const char *colon = strrchr(host_port, ':');
    if (colon) {
        size_t hlen = (size_t)(colon - host_port);
        if (hlen > 0 && hlen < sizeof(host)) {
            memcpy(host, host_port, hlen);
            host[hlen] = '\0';
        }
        port = atoi(colon + 1);
    }

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        perror("tcp socket");
        return -1;
    }
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1) {
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("tcp bind");
        close(fd);
        return -1;
    }
    if (listen(fd, 1) < 0) {
        perror("tcp listen");
        close(fd);
        return -1;
    }
    set_nonblock(fd);
    return fd;
}

int bsp_init(const bsp_config_t *cfg) {
    if (!cfg) return -1;
    memset(&g_bsp, 0, sizeof(g_bsp));
    g_bsp.udp_fd = -1;
    g_bsp.listen_fd = -1;
    g_bsp.client_fd = -1;
    g_bsp.serial_fd = -1;
    for (int i = 0; i < BSP_TOF_BEAMS; ++i) {
        g_bsp.latest_sensors.tof_ranges_m[i] = 1.20f;
    }
    g_bsp.latest_sensors.imu_accel_z_g = 1.0f;

    g_bsp.udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_bsp.udp_fd < 0) {
        perror("udp socket");
        return -1;
    }
    set_nonblock(g_bsp.udp_fd);

    memset(&g_bsp.sim_addr, 0, sizeof(g_bsp.sim_addr));
    g_bsp.sim_addr.sin_family = AF_INET;
    g_bsp.sim_addr.sin_port = htons(cfg->sim_port);
    if (inet_pton(AF_INET, cfg->sim_host, &g_bsp.sim_addr.sin_addr) != 1) {
        fprintf(stderr, "Invalid sim host: %s\n", cfg->sim_host);
        bsp_deinit();
        return -1;
    }

    const char *uri = cfg->link_uri ? cfg->link_uri : "tcp://127.0.0.1:9100";
    if (strncmp(uri, "serial://", 9) == 0) {
        g_bsp.is_serial = 1;
        g_bsp.serial_fd = open_serial_link(uri + 9);
        if (g_bsp.serial_fd < 0) {
            bsp_deinit();
            return -1;
        }
    } else {
        g_bsp.is_serial = 0;
        const char *hp = (strncmp(uri, "tcp://", 6) == 0) ? (uri + 6) : uri;
        g_bsp.listen_fd = open_tcp_server(hp);
        if (g_bsp.listen_fd < 0) {
            bsp_deinit();
            return -1;
        }
    }
    return 0;
}

void bsp_deinit(void) {
    if (g_bsp.client_fd >= 0) close(g_bsp.client_fd);
    if (g_bsp.listen_fd >= 0) close(g_bsp.listen_fd);
    if (g_bsp.serial_fd >= 0) close(g_bsp.serial_fd);
    if (g_bsp.udp_fd >= 0) close(g_bsp.udp_fd);
    g_bsp.client_fd = g_bsp.listen_fd = g_bsp.serial_fd = g_bsp.udp_fd = -1;
}

int bsp_read_sensors(bsp_sensors_t *out) {
    if (!out) return -1;
    hil_sensor_pkt_t pkt;
    while (g_bsp.udp_fd >= 0) {
        ssize_t n = recvfrom(g_bsp.udp_fd, &pkt, sizeof(pkt), 0, NULL, NULL);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            break;
        }
        if ((size_t)n != sizeof(pkt)) continue;
        uint16_t calc = proto_crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - 2U);
        if (pkt.magic != HIL_MAGIC || pkt.msg_type != HIL_MSG_SENSOR || calc != pkt.crc16) {
            continue;
        }
        g_bsp.latest_sensors.sim_time_ms = pkt.sim_time_ms;
        g_bsp.latest_sensors.wheel_speed_mps = pkt.wheel_speed_mps;
        g_bsp.latest_sensors.steer_angle_rad = pkt.steer_angle_rad;
        g_bsp.latest_sensors.imu_yaw_rate_rad_s = pkt.imu_yaw_rate_rad_s;
        g_bsp.latest_sensors.imu_pitch_deg = pkt.imu_pitch_deg;
        g_bsp.latest_sensors.imu_roll_deg = pkt.imu_roll_deg;
        g_bsp.latest_sensors.imu_accel_z_g = pkt.imu_accel_z_g;
        memcpy(g_bsp.latest_sensors.tof_ranges_m, pkt.tof_ranges_m, sizeof(pkt.tof_ranges_m));
        g_bsp.latest_sensors.flags = pkt.flags;
        g_bsp.latest_sensors.valid = 1U;
    }
    *out = g_bsp.latest_sensors;
    return 0;
}

int bsp_write_actuators(const bsp_actuators_t *act) {
    if (!act || g_bsp.udp_fd < 0) return -1;
    hil_actuator_pkt_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic = HIL_MAGIC;
    pkt.msg_type = HIL_MSG_ACTUATOR;
    pkt.ctrl_flags = act->ctrl_flags;
    pkt.seq = ++g_bsp.tx_seq;
    pkt.ctrl_time_ms = osal_now_ms();
    pkt.target_v_mps = act->target_v_mps;
    pkt.target_steer_rad = act->target_steer_rad;
    pkt.crc16 = proto_crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - 2U);

    ssize_t sent = sendto(g_bsp.udp_fd, &pkt, sizeof(pkt), 0,
                          (const struct sockaddr *)&g_bsp.sim_addr, sizeof(g_bsp.sim_addr));
    return (sent == (ssize_t)sizeof(pkt)) ? 0 : -1;
}

static void accept_if_needed(void) {
    if (g_bsp.is_serial || g_bsp.listen_fd < 0 || g_bsp.client_fd >= 0) return;
    int cfd = accept(g_bsp.listen_fd, NULL, NULL);
    if (cfd >= 0) {
        set_nonblock(cfd);
        g_bsp.client_fd = cfd;
    }
}

int bsp_link_read(uint8_t *buf, size_t max_len) {
    if (!buf || max_len == 0) return 0;
    if (g_bsp.is_serial) {
        ssize_t n = read(g_bsp.serial_fd, buf, max_len);
        if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
        return (int)n;
    }
    accept_if_needed();
    if (g_bsp.client_fd < 0) return 0;
    ssize_t n = recv(g_bsp.client_fd, buf, max_len, 0);
    if (n == 0) {
        close(g_bsp.client_fd);
        g_bsp.client_fd = -1;
        return 0;
    }
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        close(g_bsp.client_fd);
        g_bsp.client_fd = -1;
        return -1;
    }
    return (int)n;
}

int bsp_link_write(const uint8_t *buf, size_t len) {
    if (!buf || len == 0) return 0;
    if (g_bsp.is_serial) {
        ssize_t n = write(g_bsp.serial_fd, buf, len);
        if (n < 0) return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : -1;
        return (int)n;
    }
    accept_if_needed();
    if (g_bsp.client_fd < 0) return 0;
    ssize_t n = send(g_bsp.client_fd, buf, len, MSG_NOSIGNAL);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
        close(g_bsp.client_fd);
        g_bsp.client_fd = -1;
        return -1;
    }
    return (int)n;
}
