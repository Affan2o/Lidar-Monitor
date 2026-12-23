// set_lidar_ip.cpp
// Change the IP configuration stored inside a Unitree L2 LiDAR.
// Connect ONE LiDAR at a time (they all ship as 192.168.1.62).
//
// Usage:
//   set_lidar_ip --current-ip 192.168.1.62 --new-ip 192.168.1.63 \
//                --pi-ip 192.168.1.2 --pi-port 6202 [--gateway 192.168.1.1]
//
// Then power-cycle the LiDAR. It will come back at --new-ip and send its
// data to --pi-ip:--pi-port.

#include "unitree_lidar_sdk.h"

#include <cstdio>
#include <string>
#include <unistd.h>

using namespace unilidar_sdk2;

static bool parseIp(const std::string &s, uint8_t out[4]) {
    unsigned a, b, c, d;
    char extra;
    if (sscanf(s.c_str(), "%u.%u.%u.%u%c", &a, &b, &c, &d, &extra) != 4) return false;
    if (a > 255 || b > 255 || c > 255 || d > 255) return false;
    out[0] = a; out[1] = b; out[2] = c; out[3] = d;
    return true;
}

int main(int argc, char *argv[]) {
    std::string cur_ip = "192.168.1.62", new_ip, pi_ip = "192.168.1.2";
    std::string gateway = "192.168.1.1", mask = "255.255.255.0";
    unsigned short pi_port = 6201, lidar_port = 6101, cur_pi_port = 6201;

    for (int i = 1; i + 1 < argc; i += 2) {
        std::string a = argv[i], v = argv[i + 1];
        if (a == "--current-ip") cur_ip = v;
        else if (a == "--new-ip") new_ip = v;
        else if (a == "--pi-ip") pi_ip = v;
        else if (a == "--pi-port") pi_port = (unsigned short)atoi(v.c_str());
        else if (a == "--current-pi-port") cur_pi_port = (unsigned short)atoi(v.c_str());
        else if (a == "--gateway") gateway = v;
        else if (a == "--mask") mask = v;
        else { fprintf(stderr, "unknown option %s\n", a.c_str()); return 64; }
    }
    if (new_ip.empty()) {
        fprintf(stderr, "usage: set_lidar_ip --new-ip IP [--current-ip IP] [--pi-ip IP]\n"
                        "                    [--pi-port N] [--current-pi-port N]\n"
                        "                    [--gateway IP] [--mask MASK]\n");
        return 64;
    }

    LidarIpAddressConfig cfg;
    if (!parseIp(new_ip, cfg.lidar_ip) || !parseIp(pi_ip, cfg.user_ip) ||
        !parseIp(gateway, cfg.gateway) || !parseIp(mask, cfg.subnet_mask)) {
        fprintf(stderr, "bad IP address argument\n");
        return 64;
    }
    cfg.lidar_port = lidar_port;
    cfg.user_port = pi_port;

    UnitreeLidarReader *lreader = createUnitreeLidarReader();
    if (lreader->initializeUDP(lidar_port, cur_ip, cur_pi_port, pi_ip)) {
        fprintf(stderr, "UDP init failed. Is %s assigned to this Pi?\n", pi_ip.c_str());
        return 2;
    }
    sleep(1);
    lreader->setLidarIpAddressConfig(cfg);
    sleep(1);
    // closeUDP() is not called: SDK 2.x recurses forever in ~UDPHandler. Process exit frees the socket.

    printf("Sent: LiDAR %s -> %s, data to %s:%u, gateway %s.\n"
           "Now power-cycle the LiDAR, then: ping %s\n",
           cur_ip.c_str(), new_ip.c_str(), pi_ip.c_str(), pi_port,
           gateway.c_str(), new_ip.c_str());
    return 0;
}
