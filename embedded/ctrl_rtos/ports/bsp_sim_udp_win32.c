#define WIN32_LEAN_AND_MEAN

#include "bsp.h"
#include "osal.h"
#include "proto.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <winsock2.h>
#include <ws2tcpip.h>

#define HIL_MAGIC 0x4652U
#define HIL_MSG_SENSOR 0x01U
#define HIL_MSG_ACTUATOR 0x02U

#ifdef _MSC_VER
#pragma pack(push, 1)
#define BSP_PACKED
#else
#define BSP_PACKED __attribute__((packed))
#endif

typedef struct BSP_PACKED {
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

typedef struct BSP_PACKED {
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

#ifdef _MSC_VER
#pragma pack(pop)
#endif

_Static_assert(sizeof(hil_sensor_pkt_t) == 98, "hil_sensor_pkt_t must be 98 bytes");
_Static_assert(sizeof(hil_actuator_pkt_t) == 24, "hil_actuator_pkt_t must be 24 bytes");

typedef struct {
    int wsa_started;
    SOCKET udp_fd;
    struct sockaddr_in sim_addr;
    uint32_t tx_seq;
    bsp_sensors_t latest_sensors;

    SOCKET listen_fd;
    SOCKET client_fd;
} bsp_sim_state_t;

static bsp_sim_state_t g_bsp = {
    .wsa_started = 0,
    .udp_fd = INVALID_SOCKET,
    .listen_fd = INVALID_SOCKET,
    .client_fd = INVALID_SOCKET,
};

static int set_nonblock(SOCKET fd) {
    u_long mode = 1;
    return ioctlsocket(fd, FIONBIO, &mode);
}

static SOCKET open_tcp_server(const char *host_port) {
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

    SOCKET fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd == INVALID_SOCKET) {
        fprintf(stderr, "tcp socket failed: %d\n", WSAGetLastError());
        return INVALID_SOCKET;
    }
    int yes = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, (const char *)&yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, host, &addr.sin_addr) != 1) {
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    }
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) == SOCKET_ERROR) {
        fprintf(stderr, "tcp bind failed: %d\n", WSAGetLastError());
        closesocket(fd);
        return INVALID_SOCKET;
    }
    if (listen(fd, 1) == SOCKET_ERROR) {
        fprintf(stderr, "tcp listen failed: %d\n", WSAGetLastError());
        closesocket(fd);
        return INVALID_SOCKET;
    }
    set_nonblock(fd);
    return fd;
}

int bsp_init(const bsp_config_t *cfg) {
    if (!cfg) return -1;
    memset(&g_bsp, 0, sizeof(g_bsp));
    g_bsp.udp_fd = INVALID_SOCKET;
    g_bsp.listen_fd = INVALID_SOCKET;
    g_bsp.client_fd = INVALID_SOCKET;

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        fprintf(stderr, "WSAStartup failed\n");
        return -1;
    }
    g_bsp.wsa_started = 1;

    for (int i = 0; i < BSP_TOF_BEAMS; ++i) {
        g_bsp.latest_sensors.tof_ranges_m[i] = 1.20f;
    }
    g_bsp.latest_sensors.imu_accel_z_g = 1.0f;

    g_bsp.udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_bsp.udp_fd == INVALID_SOCKET) {
        fprintf(stderr, "udp socket failed: %d\n", WSAGetLastError());
        bsp_deinit();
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
        fprintf(stderr, "serial:// links are not supported in the Windows SIM build; use tcp://host:port\n");
        bsp_deinit();
        return -1;
    }
    const char *hp = (strncmp(uri, "tcp://", 6) == 0) ? (uri + 6) : uri;
    g_bsp.listen_fd = open_tcp_server(hp);
    if (g_bsp.listen_fd == INVALID_SOCKET) {
        bsp_deinit();
        return -1;
    }
    return 0;
}

void bsp_deinit(void) {
    if (g_bsp.client_fd != INVALID_SOCKET) closesocket(g_bsp.client_fd);
    if (g_bsp.listen_fd != INVALID_SOCKET) closesocket(g_bsp.listen_fd);
    if (g_bsp.udp_fd != INVALID_SOCKET) closesocket(g_bsp.udp_fd);
    g_bsp.client_fd = g_bsp.listen_fd = g_bsp.udp_fd = INVALID_SOCKET;
    if (g_bsp.wsa_started) {
        WSACleanup();
        g_bsp.wsa_started = 0;
    }
}

int bsp_read_sensors(bsp_sensors_t *out) {
    if (!out) return -1;
    hil_sensor_pkt_t pkt;
    while (g_bsp.udp_fd != INVALID_SOCKET) {
        int n = recvfrom(g_bsp.udp_fd, (char *)&pkt, (int)sizeof(pkt), 0, NULL, NULL);
        if (n == SOCKET_ERROR) {
            int err = WSAGetLastError();
            if (err == WSAEWOULDBLOCK || err == WSAECONNRESET) break;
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
    if (!act || g_bsp.udp_fd == INVALID_SOCKET) return -1;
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

    int sent = sendto(g_bsp.udp_fd, (const char *)&pkt, (int)sizeof(pkt), 0,
                      (const struct sockaddr *)&g_bsp.sim_addr, (int)sizeof(g_bsp.sim_addr));
    return (sent == (int)sizeof(pkt)) ? 0 : -1;
}

static void accept_if_needed(void) {
    if (g_bsp.listen_fd == INVALID_SOCKET || g_bsp.client_fd != INVALID_SOCKET) return;
    SOCKET cfd = accept(g_bsp.listen_fd, NULL, NULL);
    if (cfd != INVALID_SOCKET) {
        set_nonblock(cfd);
        g_bsp.client_fd = cfd;
    }
}

int bsp_link_read(uint8_t *buf, size_t max_len) {
    if (!buf || max_len == 0) return 0;
    accept_if_needed();
    if (g_bsp.client_fd == INVALID_SOCKET) return 0;
    int n = recv(g_bsp.client_fd, (char *)buf, (int)max_len, 0);
    if (n == 0) {
        closesocket(g_bsp.client_fd);
        g_bsp.client_fd = INVALID_SOCKET;
        return 0;
    }
    if (n == SOCKET_ERROR) {
        int err = WSAGetLastError();
        if (err == WSAEWOULDBLOCK) return 0;
        closesocket(g_bsp.client_fd);
        g_bsp.client_fd = INVALID_SOCKET;
        return -1;
    }
    return n;
}

int bsp_link_write(const uint8_t *buf, size_t len) {
    if (!buf || len == 0) return 0;
    accept_if_needed();
    if (g_bsp.client_fd == INVALID_SOCKET) return 0;
    int n = send(g_bsp.client_fd, (const char *)buf, (int)len, 0);
    if (n == SOCKET_ERROR) {
        int err = WSAGetLastError();
        if (err == WSAEWOULDBLOCK) return 0;
        closesocket(g_bsp.client_fd);
        g_bsp.client_fd = INVALID_SOCKET;
        return -1;
    }
    return n;
}
