#!/usr/bin/env bash
# One-time installer for the LiDAR Area Monitor on Raspberry Pi OS (64-bit).
# Run from the project folder:  ./install.sh
set -euo pipefail
cd "$(dirname "$0")"
DIR="$PWD"
RUN_USER="${SUDO_USER:-$USER}"

if [[ "$(uname -m)" != "aarch64" ]]; then
  echo "ERROR: this OS is $(uname -m). Unitree's L2 SDK needs 64-bit (aarch64)."
  echo "Re-flash with 'Raspberry Pi OS Lite (64-bit)' using Raspberry Pi Imager."
  exit 1
fi

echo "==> Installing packages"
sudo apt-get update
sudo apt-get install -y git build-essential tcpdump \
  python3-numpy python3-scipy python3-flask python3-waitress

echo "==> Building capture tools against unilidar_sdk2"
./capture/build.sh

echo "==> Installing systemd service (runs as $RUN_USER)"
sudo tee /etc/systemd/system/lidar-monitor.service >/dev/null <<EOF
[Unit]
Description=LiDAR Area Monitor (Unitree L2)
After=network-online.target
Wants=network-online.target

[Service]
User=$RUN_USER
WorkingDirectory=$DIR/monitor
ExecStart=/usr/bin/python3 $DIR/monitor/app.py --config $DIR/config.toml
Restart=always
RestartSec=10
Environment=PYTHONUNBUFFERED=1

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable --now lidar-monitor
sleep 3
systemctl --no-pager --lines=5 status lidar-monitor || true

IP="$(hostname -I | awk '{print $1}')"
echo
echo "Dashboard: http://$IP:8080   (logs: journalctl -u lidar-monitor -f)"
