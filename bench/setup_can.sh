#!/bin/bash
# Bring can0 up or down for a CANable V2 with slcan (serial) firmware.
#
#   ./bench/setup_can.sh          bring can0 up at 500 kbit/s
#   ./bench/setup_can.sh down     take can0 down and release the adapter
#
# With slcan firmware the adapter is a serial port, not a network device. slcand
# connects that port to a normal can0 interface, so candump, cansend and
# python-can work as usual. Uses sudo, so run it yourself.
set -euo pipefail

# USB vendor:product ID of the CANable. The port is looked up by this ID, because
# the ESP32 is also a /dev/ttyACM* device and the numbers can swap on replugging.
USB_ID="16d0:117e"

find_adapter() {
  local found=() dev props
  for dev in /dev/ttyACM*; do
    [ -e "$dev" ] || continue
    props=$(udevadm info -q property "$dev")
    if grep -qx "ID_VENDOR_ID=${USB_ID%:*}" <<<"$props" &&
       grep -qx "ID_MODEL_ID=${USB_ID#*:}" <<<"$props"; then
      found+=("$dev")
    fi
  done
  if [ ${#found[@]} -ne 1 ]; then
    echo "Expected one CANable ($USB_ID), found ${#found[@]}." >&2
    return 1
  fi
  echo "${found[0]}"
}

port=$(find_adapter)

if [ "${1:-up}" = "down" ]; then
  sudo ip link set can0 down
  sudo pkill -f "^slcand .*$port can0\$"   # only the slcand started for this port
  echo "can0 is down"
  exit 0
fi

if ip link show can0 >/dev/null 2>&1; then
  echo "can0 already exists. Run '$0 down' first to restart it." >&2
  exit 1
fi

sudo modprobe slcan
# -o: open the channel   -c: close it again when slcand exits
# -s6: 500 kbit/s, must match CanRate on the motor
sudo slcand -o -c -s6 "$port" can0

# slcand runs in the background, so can0 appears a moment later.
for _ in $(seq 20); do
  ip link show can0 >/dev/null 2>&1 && break
  sleep 0.1
done
# A longer queue than the default 10 frames, so that bursts do not fail to send.
sudo ip link set can0 txqueuelen 100
sudo ip link set can0 up
ip -br link show can0
echo "can0 is up at 500 kbit/s on $port"
