# LiDAR Area Monitor: Unitree L2 + Raspberry Pi 3B+

This tool scans the area in front of each L2 on a schedule (default every 15 min,
switchable to 5 / 30 / 60 min in the UI). Each scan is compared with a
**baseline**, and you can also compare it with the **previous scan**, **1 hour
earlier** or **24 hours earlier**. It reports:

- **Entities**: clusters of points that weren't there before (people, vehicles,
  debris, fallen material). Each one is tagged NEW, PERSISTING (seen in the
  previous scan too) or REMOVED (was in the reference scan but is gone now).
- **Surface movement**: how far flat surfaces (wall, floor) have moved, measured
  on 20 cm patches. It gives a signed value (+ = toward the sensor), so a wall
  bulging out or settling back shows up even when nothing "new" appears.
- **Sensor tilt**, from the L2's built-in IMU. If the mount gets knocked, every
  point moves and the comparison is meaningless, so you get an alert for it.
- **Dirty window %**, as reported by the L2 itself.

There's a web dashboard at `http://<pi-ip>:8080` (top, front and side views,
trend chart, scan history). Under the hood a small C++ program built on
Unitree's `unilidar_sdk2` takes each capture as a separate process, so a cable
or LiDAR glitch costs you one scan, not a frozen UI.

```
lidar-monitor/
├── config.toml              ← LiDAR IPs, interval, thresholds
├── install.sh               ← one-shot installer (packages, build, service)
├── capture/
│   ├── lidar_capture.cpp    ← grabs N seconds of points over UDP
│   ├── set_lidar_ip.cpp     ← changes a LiDAR's stored IP
│   └── build.sh
└── monitor/
    ├── app.py               ← scheduler + storage + web API
    ├── processing.py        ← cleanup, change detection, clustering, tracking
    └── static/index.html    ← dashboard
```

---

## 1. Flash a 64-bit OS on the Pi (required)

Unitree ships the L2 SDK only as **aarch64** and **x86_64** libraries. A 32-bit
Pi OS **will not work**. The Pi 3B+ runs 64-bit fine.

1. Open **Raspberry Pi Imager** and pick: Raspberry Pi 3 → **Raspberry Pi OS Lite (64-bit)**.
2. In the ⚙ settings: set hostname `lidar-pi`, a username and password, enable SSH,
   and add your Wi-Fi for bench testing.
3. Boot the Pi, SSH in, and check: `uname -m` should print `aarch64`.

## 2. Plan the IP addresses

Every L2 leaves the factory as `192.168.1.62`. By default it sends its data to
`192.168.1.2:6201`, with gateway `192.168.1.1`. Conveniently, the RUT951's
default LAN address is also `192.168.1.1`, and its DHCP pool starts at `.100`,
so the plan below fits without touching the router:

| Device        | IP              | Sends data to Pi port |
|---------------|-----------------|-----------------------|
| RUT951 router | 192.168.1.1     | – |
| Raspberry Pi  | **192.168.1.2** (static) | – |
| L2-A          | 192.168.1.62 (factory)   | 6201 |
| L2-B          | 192.168.1.63    | 6202 |
| L2-C          | 192.168.1.64    | 6203 |

Each LiDAR also gets its own Pi port. That keeps one LiDAR's packets out of
another LiDAR's capture.

**Wiring at site:** the RUT951 has 4 Ethernet ports (1 WAN + 3 LAN, 10/100). Your
uplink is 4G, so in the RUT951 web UI go to **Network → WAN/LAN** and set the WAN
port to LAN. That gives you 4 LAN ports: Pi + 3 LiDARs. (Alternatively, use a
small 12 V 5-port switch.) 100 Mbps is plenty, since each L2 sends only a few Mbps.

**Bench test:** plug the L2's Ethernet straight into the Pi. Use Wi-Fi for internet.

Each L2 needs its own 12 V supply on its cable's power lead. Ethernet only
carries data.

## 3. Give the Pi its static IP (192.168.1.2)

Raspberry Pi OS Bookworm and later use NetworkManager. Find the wired
connection's name with `nmcli con show` (usually `Wired connection 1`).

**At site (internet via the RUT951):**
```bash
sudo nmcli con mod "Wired connection 1" ipv4.method manual \
  ipv4.addresses 192.168.1.2/24 ipv4.gateway 192.168.1.1 ipv4.dns "1.1.1.1 8.8.8.8"
sudo nmcli con up "Wired connection 1"
```

**On the bench (LiDAR straight into the Pi, internet over Wi-Fi):**
```bash
sudo nmcli con mod "Wired connection 1" ipv4.method manual \
  ipv4.addresses 192.168.1.2/24 ipv4.gateway "" ipv4.never-default yes
sudo nmcli con up "Wired connection 1"
```
Use `never-default` on the bench so Ethernet doesn't steal the internet route
from Wi-Fi. Caveat: if your home Wi-Fi is also 192.168.1.x, the two networks
clash. In that case, test with the Pi on a phone hotspot instead.

Check it: `ip -4 addr show eth0` should list `192.168.1.2/24`. Then:
```bash
ping -c 3 192.168.1.62      # LiDAR powered and plugged in
```

## 4. Install

Copy this folder to the Pi (e.g. `scp -r lidar-monitor pi@lidar-pi.local:~`), then:
```bash
cd ~/lidar-monitor
chmod +x install.sh capture/build.sh
./install.sh
```
The installer pulls numpy/scipy/flask from apt, clones Unitree's `unilidar_sdk2`,
compiles the two tools, and installs a `lidar-monitor` systemd service. The
service starts at boot and restarts itself if it ever crashes.

**Test a capture by hand first** (do this before trusting the dashboard):
```bash
sudo systemctl stop lidar-monitor
./capture/bin/lidar_capture --out /tmp/test.bin --seconds 5
# last line should be like:
# {"ok":true,"points":310000,"clouds":...,"accel":[...],"dirty_pct":0.00,...}
sudo systemctl start lidar-monitor
```

Then open **http://192.168.1.2:8080** from a laptop on the same network.

## 5. Add LiDAR B and C (one at a time!)

All of them start at `.62`, so connect **only the new LiDAR** while you change it:

```bash
sudo systemctl stop lidar-monitor
# L2-B
./capture/bin/set_lidar_ip --new-ip 192.168.1.63 --pi-port 6202
#   power-cycle it, then:  ping 192.168.1.63
# L2-C (B can stay connected, it's on .63 now)
./capture/bin/set_lidar_ip --new-ip 192.168.1.64 --pi-port 6203
#   power-cycle it, then:  ping 192.168.1.64
```
In `config.toml`, set `enabled = true` for L2-B and L2-C. Restart:
`sudo systemctl restart lidar-monitor`. Tabs for each LiDAR appear in the UI.

Label each LiDAR physically with its IP. If one is ever lost, Unitree's
Unilidar 2 Windows app can read and reset it.

## 6. Using the dashboard

- **First scan = baseline, automatically.** When the area is clean (no people,
  vehicles or tools in view), click that scan in the history table, then
  **Use selected scan as baseline**.
- **"vs baseline / previous / 1 h / 24 h"** changes what the current scan is
  compared with. Use "previous" for "what happened in the last 15 min" and
  "baseline" for long-term change.
- **Top / Front / Side** views: L2 frame is X forward, Y left, Z up. For a wall
  in front of the sensor, **Front view** shows the wall face. Moved patches
  appear in yellow, new material in orange, and entity boxes in red/amber/grey.
  Scroll to zoom, drag to pan, **Fit** to reset.
- **Trend → "Largest patch move"** is the deformation number to watch.
- After you **re-mount or move a sensor**, set a new baseline. The tilt alert
  tells you when that's needed.

## 7. Tuning (do this after a day of running)

All settings live in `config.toml`. Restart the service after editing.

| Setting | What it does | Start with |
|---|---|---|
| `roi` (per LiDAR) | Crop box. Cut out roads, footpaths, sky. | e.g. only 0.2–2.5 m in X for a wall at 1.9 m |
| `change_threshold` | How far a point must be from the reference to count as "new" | 0.08 m |
| `alert_shift_m` | Alert when any 20 cm patch moves more than this | 0.02 m. Set to ~2× the largest value you see on a quiet day |
| `entity_min_size` / `entity_min_points` | Ignore tiny clusters (birds, leaves, dust) | 0.10 m / 20 |
| `voxel_min_points` | Raise to 2–3 if rain/dust causes speckle | 1 |
| `capture.seconds` | Longer = denser cloud = lower noise | 10 s |
| `stop_between_scans` | Motor off between scans (saves power on solar) | true |

**Noise floor:** a static simulated wall reads about 0.5 cm p95 and about 1 cm
for the largest patch. Real L2 data will differ, so run it on a quiet day and
read the trend chart before you trust a 2 cm alert.

## 8. Storage

Each scan keeps a compressed cloud of ~350 KB. `keep_scans = 500` is about
5 days at 15-minute intervals, ~175 MB per LiDAR. Older clouds are deleted
automatically, but their **metrics stay in the history forever** (SQLite in
`~/lidar-data/monitor.db`). Use a good-quality, high-endurance SD card.

## 9. Remote access

Don't port-forward 8080 to the internet; the dashboard has no login. Use
**Teltonika RMS Connect** (remote HTTP to a LAN device) or a VPN (WireGuard
on the RUT951) instead.

## 10. Troubleshooting

| Symptom | Check |
|---|---|
| `no data from 192.168.1.62` | `ping 192.168.1.62`. 12 V on the LiDAR? Pi really `192.168.1.2`? (`ip -4 addr`) |
| Ping works but no data | `sudo tcpdump -ni eth0 udp port 6201` should show a flood of packets. If they go to a different port or IP, the LiDAR's target config differs. Fix it with `set_lidar_ip --current-ip ... --new-ip ...` |
| `UDP init failed` | Another program (an SDK example, a second app instance) is using the port |
| `architecture is armv7l` | 32-bit OS. Re-flash the 64-bit image (step 1) |
| Everything shows as changed | Sensor moved (check the tilt value). Set a new baseline |
| Logs | `journalctl -u lidar-monitor -f` |

**Try without hardware:** `python3 monitor/app.py --simulate --scan-on-start`
generates a fake wall with a slowly growing bulge and people wandering through.
