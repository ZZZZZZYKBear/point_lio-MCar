#!/bin/bash
set -euo pipefail

# Detect serial port for lidar and avoid CH34x (reserved for MCU comms).
# Selection order:
# 1) Explicit VID/PID match from env: LSLIDAR_USB_VID + LSLIDAR_USB_PID
# 2) Preferred USB-UART bridges for lidar (CP210x/FTDI/PL2303)
# 3) Any non-CH34x serial device
# 4) If only one serial device exists, use it as fallback

CH34X_VID="1a86"
CH34X_PIDS=("7523" "7522" "5523" "55d4" "55d3")

PREFERRED_PAIRS=(
  "10c4:ea60"  # CP210x
  "0403:6001"  # FTDI FT232
  "0403:6015"  # FTDI FT231X
  "067b:2303"  # PL2303
)

wanted_vid="${LSLIDAR_USB_VID:-}"
wanted_pid="${LSLIDAR_USB_PID:-}"

normalize_hex() {
  echo "$1" | tr 'A-Z' 'a-z'
}

get_prop() {
  local dev="$1"
  local key="$2"
  udevadm info -q property -n "$dev" 2>/dev/null | awk -F= -v k="$key" '$1==k {print $2; exit}'
}

is_ch34x_pid() {
  local pid="$1"
  local p
  for p in "${CH34X_PIDS[@]}"; do
    if [[ "$pid" == "$p" ]]; then
      return 0
    fi
  done
  return 1
}

is_preferred_pair() {
  local vid="$1"
  local pid="$2"
  local pair
  for pair in "${PREFERRED_PAIRS[@]}"; do
    if [[ "${vid}:${pid}" == "$pair" ]]; then
      return 0
    fi
  done
  return 1
}

pick_first_sorted() {
  local arr=("$@")
  if [[ ${#arr[@]} -eq 0 ]]; then
    return 1
  fi
  printf '%s\n' "${arr[@]}" | sort | head -n1
}

candidates=()
for d in /dev/ttyUSB* /dev/ttyACM*; do
  [[ -e "$d" ]] || continue
  candidates+=("$d")
done

if [[ ${#candidates[@]} -eq 0 ]]; then
  echo "未发现串口设备（/dev/ttyUSB* 或 /dev/ttyACM*）" >&2
  exit 2
fi

explicit_matches=()
preferred_matches=()
non_ch34x_matches=()

wanted_vid="$(normalize_hex "$wanted_vid")"
wanted_pid="$(normalize_hex "$wanted_pid")"

for dev in "${candidates[@]}"; do
  vid="$(normalize_hex "$(get_prop "$dev" "ID_VENDOR_ID")")"
  pid="$(normalize_hex "$(get_prop "$dev" "ID_MODEL_ID")")"

  if [[ -n "$wanted_vid" && -n "$wanted_pid" && "$vid" == "$wanted_vid" && "$pid" == "$wanted_pid" ]]; then
    explicit_matches+=("$dev")
    continue
  fi

  if is_preferred_pair "$vid" "$pid"; then
    preferred_matches+=("$dev")
  fi

  if [[ "$vid" == "$CH34X_VID" ]] && is_ch34x_pid "$pid"; then
    continue
  fi

  non_ch34x_matches+=("$dev")
done

if port="$(pick_first_sorted "${explicit_matches[@]}")"; then
  echo "$port"
  exit 0
fi

if port="$(pick_first_sorted "${preferred_matches[@]}")"; then
  echo "$port"
  exit 0
fi

if port="$(pick_first_sorted "${non_ch34x_matches[@]}")"; then
  echo "$port"
  exit 0
fi

if [[ ${#candidates[@]} -eq 1 ]]; then
  echo "${candidates[0]}"
  exit 0
fi

echo "仅检测到 CH34x 设备（通常为下位机），未找到可用于雷达的独立串口。" >&2
echo "可手动指定: LSLIDAR_SERIAL_PORT=/dev/ttyUSBx" >&2
exit 3
