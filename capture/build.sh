#!/usr/bin/env bash
# Builds lidar_capture and set_lidar_ip against Unitree's unilidar_sdk2.
# Needs a 64-bit OS on the Pi (the SDK ships only aarch64/x86_64 libraries).
set -euo pipefail
cd "$(dirname "$0")"

ARCH="$(uname -m)"
if [[ "$ARCH" != "aarch64" && "$ARCH" != "x86_64" ]]; then
  echo "ERROR: architecture is '$ARCH'. Unitree's SDK only ships aarch64/x86_64."
  echo "Flash Raspberry Pi OS Lite (64-bit) and try again."
  exit 1
fi

SDK="${SDK:-$PWD/unilidar_sdk2}"
if [[ ! -d "$SDK" ]]; then
  git clone --depth 1 https://github.com/unitreerobotics/unilidar_sdk2.git "$SDK"
fi
INC="$SDK/unitree_lidar_sdk/include"
LIB="$SDK/unitree_lidar_sdk/lib/$ARCH"

mkdir -p bin
for prog in lidar_capture set_lidar_ip; do
  echo "Building $prog ..."
  g++ -O2 -std=c++17 -I"$INC" "$prog.cpp" -L"$LIB" -lunilidar_sdk2 -lpthread -o "bin/$prog"
done
echo "Done: $(ls bin)"
