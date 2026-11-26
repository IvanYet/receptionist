#!/usr/bin/env bash
set -euo pipefail
printf 'Available ESP32 USB serial names:\n'
ls -l /dev/serial/by-id/ 2>/dev/null || true
printf '\nPotential serial ports:\n'
ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || true
printf '\nUse the ARM ESP32 port, not the Base or Master port.\n'
