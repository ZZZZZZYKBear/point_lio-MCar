#!/bin/bash
set -euo pipefail

WORKSPACE_DIR="/home/nano/slam_ws"
RULE_SRC="${WORKSPACE_DIR}/99-slam-serial-alias.rules"
RULE_DST="/etc/udev/rules.d/99-slam-serial-alias.rules"

if [[ ! -f "${RULE_SRC}" ]]; then
  echo "规则文件不存在: ${RULE_SRC}" >&2
  exit 1
fi

if [[ "${EUID}" -ne 0 ]]; then
  echo "请使用 sudo 运行: sudo bash ${WORKSPACE_DIR}/install_serial_alias_rules.sh" >&2
  exit 2
fi

cp "${RULE_SRC}" "${RULE_DST}"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
sleep 1

echo "udev 规则已安装: ${RULE_DST}"
ls -l /dev/lslidar /dev/mcu 2>/dev/null || true
