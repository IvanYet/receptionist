#!/bin/bash
# Keep the wheel bridge running: restart it whenever the USB link drops.
PORT=/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_7C:4F:AD:BC:A7:A8-if00
while true; do
  [ -e "$PORT" ] && ros2 run my_esp_driver esp_bridge --ros-args -p port:=$PORT
  echo "=== esp_bridge stopped $(date +%T), restarting ==="
  sleep 2
done
