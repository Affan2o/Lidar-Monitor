// lidar_capture.cpp
// One-shot capture from a Unitree L2 LiDAR over Ethernet (UDP).
//
// Starts the motor, waits for warm-up, accumulates points for N seconds,
// writes them to a binary file (float32 x,y,z,intensity per point),
// optionally stops the motor again, and prints one JSON line with stats.
//
// The Python monitor calls this once per scan, so a LiDAR/network hiccup
// can never freeze the UI: the worst case is one failed scan.
//
// Build (on the Pi, 64-bit OS):  see build.sh
//
// Usage:
//   lidar_capture --lidar-ip 192.168.1.62 --local-ip 192.168.1.2 \
//                 --lidar-port 6101 --local-port 6201 \
//                 --warmup 3 --seconds 10 --out /tmp/scan.bin [--stop-after]

#include "unitree_lidar_sdk.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

using namespace unilidar_sdk2;
using Clock = std::chrono::steady_clock;

static double secondsSince(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

static void usage() {
    fprintf(stderr,
            "usage: lidar_capture --out FILE [--lidar-ip IP] [--lidar-port N]\n"
            "                     [--local-ip IP] [--local-port N] [--warmup S]\n"
            "                     [--seconds S] [--timeout S] [--range-min M]\n"
            "                     [--range-max M] [--stop-after]\n");
}

int main(int argc, char *argv[]) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    std::string lidar_ip = "192.168.1.62";
    std::string local_ip = "192.168.1.2";
    unsigned short lidar_port = 6101;
    unsigned short local_port = 6201;
    double warmup = 3.0, seconds = 10.0, timeout = 15.0;
    float range_min = 0.05f, range_max = 30.0f;
    bool stop_after = false;
    std::string out;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&](void) -> const char * {
            if (i + 1 >= argc) { usage(); exit(64); }
            return argv[++i];
        };
        if (a == "--lidar-ip") lidar_ip = next();
        else if (a == "--local-ip") local_ip = next();
        else if (a == "--lidar-port") lidar_port = (unsigned short)atoi(next());
        else if (a == "--local-port") local_port = (unsigned short)atoi(next());
        else if (a == "--warmup") warmup = atof(next());
        else if (a == "--seconds") seconds = atof(next());
        else if (a == "--timeout") timeout = atof(next());
        else if (a == "--range-min") range_min = (float)atof(next());
        else if (a == "--range-max") range_max = (float)atof(next());
        else if (a == "--stop-after") stop_after = true;
        else if (a == "--out") out = next();
        else { usage(); return 64; }
    }
    if (out.empty()) { usage(); return 64; }

    UnitreeLidarReader *lreader = createUnitreeLidarReader();
    if (lreader->initializeUDP(lidar_port, lidar_ip, local_port, local_ip,
                               18, true, range_min, range_max)) {
        printf("{\"ok\":false,\"error\":\"UDP init failed (is %s assigned to this Pi?)\"}\n",
               local_ip.c_str());
        return 2;
    }

    lreader->setLidarWorkMode(0);  // 0 = factory default: Ethernet, 3D, IMU on
    lreader->startLidarRotation();

    // Wait for the first packet of any kind so we know the LiDAR is talking.
    auto t0 = Clock::now();
    bool alive = false;
    while (secondsSince(t0) < timeout) {
        if (lreader->runParse() != 0) { alive = true; break; }
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    if (!alive) {
        printf("{\"ok\":false,\"error\":\"no data from %s:%u within %.0fs "
               "(check cable, power, IP, firewall)\"}\n",
               lidar_ip.c_str(), lidar_port, timeout);
        // closeUDP() is not called: SDK 2.x recurses forever in ~UDPHandler. Process exit frees the socket.
        return 3;
    }

    // Warm-up: let the motor reach speed, discard data.
    t0 = Clock::now();
    while (secondsSince(t0) < warmup) {
        if (lreader->runParse() == 0)
            std::this_thread::sleep_for(std::chrono::microseconds(200));
    }

    // Capture.
    std::vector<float> buf;
    buf.reserve((size_t)(seconds * 70000 * 4));
    PointCloudUnitree cloud;
    LidarImuData imu;
    double acc[3] = {0, 0, 0};
    long imu_n = 0, clouds = 0;

    t0 = Clock::now();
    while (secondsSince(t0) < seconds) {
        int r = lreader->runParse();
        if (r == LIDAR_POINT_DATA_PACKET_TYPE) {
            if (lreader->getPointCloud(cloud)) {
                ++clouds;
                for (const auto &p : cloud.points) {
                    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
                        continue;
                    buf.push_back(p.x);
                    buf.push_back(p.y);
                    buf.push_back(p.z);
                    buf.push_back(p.intensity);
                }
            }
        } else if (r == LIDAR_IMU_DATA_PACKET_TYPE) {
            if (lreader->getImuData(imu)) {
                for (int k = 0; k < 3; ++k) acc[k] += imu.linear_acceleration[k];
                ++imu_n;
            }
        } else if (r == 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    }

    float dirty = -1.0f;
    lreader->getDirtyPercentage(dirty);  // non-blocking; -1 if not reported yet

    if (stop_after) lreader->stopLidarRotation();

    FILE *f = fopen(out.c_str(), "wb");
    if (!f) {
        printf("{\"ok\":false,\"error\":\"cannot write %s\"}\n", out.c_str());
        // closeUDP() is not called: SDK 2.x recurses forever in ~UDPHandler. Process exit frees the socket.
        return 4;
    }
    if (!buf.empty()) fwrite(buf.data(), sizeof(float), buf.size(), f);
    fclose(f);

    std::string fw;
    lreader->getVersionOfLidarFirmware(fw);
    // closeUDP() is not called: SDK 2.x recurses forever in ~UDPHandler. Process exit frees the socket.

    if (imu_n > 0)
        for (int k = 0; k < 3; ++k) acc[k] /= (double)imu_n;

    printf("{\"ok\":true,\"points\":%zu,\"clouds\":%ld,\"imu_samples\":%ld,"
           "\"accel\":[%.5f,%.5f,%.5f],\"dirty_pct\":%.2f,\"firmware\":\"%s\"}\n",
           buf.size() / 4, clouds, imu_n, acc[0], acc[1], acc[2], dirty, fw.c_str());
    return 0;
}
