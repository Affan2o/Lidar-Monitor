# LiDAR Area Monitor

Watch an area with a laser scanner and find out what changed.

A Raspberry Pi takes a 3D scan with a Unitree L2 LiDAR on a schedule, compares it with earlier scans, and shows the results on a web dashboard. It can tell you when something new appears, when something is gone, and when a wall or floor has moved.

<!-- Add photos and videos here -->

## What it does

- **Spots new and removed objects.** People, vehicles, debris or fallen material show up as boxes, tagged new, persisting or removed.
- **Measures surface movement.** Flat surfaces such as walls and floors are checked in 20 cm patches, so a slow bulge or settlement is visible even when nothing new appears.
- **Warns when the sensor itself moves.** The LiDAR's motion sensor detects a knocked or tilted mount.
- **Reports a dirty sensor window.**
- **Keeps history.** Trend chart and scan history, with top, front and side views of each scan.

## How it works

1. **Scan.** Every 15 minutes by default (5, 30 or 60 from the dashboard), a small C++ program records a few seconds of points from the LiDAR.
2. **Clean up.** Points are cropped, averaged into a 5 cm grid and de-noised.
3. **Compare.** The scan is checked against a baseline (a reference scan) and the previous scan. The dashboard can also compare with 1 hour or 24 hours earlier.
4. **Alert.** New objects, surface movement, sensor tilt and a dirty window are flagged on the dashboard.

Alerts appear on the dashboard only. No email or SMS is sent.

## Try it without any hardware

A simulation mode generates a fake wall with a growing bulge and objects that come and go. You need Python 3.11 or newer.

```bash
pip install numpy scipy flask
python monitor/app.py --simulate --scan-on-start
```

Then open <http://localhost:8080>.

## Hardware
<img width="1599" height="899" alt="image" src="https://github.com/user-attachments/assets/358f2cd7-1ee3-4988-aa68-1911c05e2e84" />

<img width="899" height="1599" alt="image" src="https://github.com/user-attachments/assets/416f59db-c2ea-4d8e-a787-9f25066d893f" />


- Unitree L2 LiDAR (one or more), each with its own 12 V supply
- Raspberry Pi 3B+ running a **64-bit** OS
- A network connecting them (a router or switch, or a direct cable for bench testing)

## Installation

On the Pi, after setting up the network:

```bash
./install.sh
```

The full guide covers flashing the OS, IP addresses, wiring, adding more LiDARs, tuning and troubleshooting: **[Setup guide](docs/SETUP.md)**.

## Project layout

| Path | What it is |
|---|---|
| `capture/` | C++ tools that record scans and set a LiDAR's IP address |
| `monitor/` | Python scheduler, processing and web dashboard |
| `config.toml` | LiDAR addresses, scan interval and alert thresholds |
| `install.sh` | Installer and background service setup |

## Security note

The dashboard has no login. Keep it on a private network or reach it through a VPN, and do not expose port 8080 to the internet.

## Credits

Uses Unitree's [unilidar_sdk2](https://github.com/unitreerobotics/unilidar_sdk2), which the build script downloads separately.
