#!/bin/bash
set -e

source /home/nano/slam_ws/devel/setup.bash

SERIES="${1:-${LSLIDAR_SERIES:-x10}}"
MODEL="${2:-${LSLIDAR_MODEL:-M10P}}"
DEVICE_IP="${3:-${LSLIDAR_DEVICE_IP:-192.168.1.200}}"
MSOP_PORT="${4:-${LSLIDAR_MSOP_PORT:-2368}}"
DIFOP_PORT="${5:-${LSLIDAR_DIFOP_PORT:-2369}}"
CONN_MODE="${6:-${LSLIDAR_CONN_MODE:-serial}}"
SERIAL_PORT="${7:-${LSLIDAR_SERIAL_PORT:-auto}}"
SERIAL_BAUD="${8:-${LSLIDAR_SERIAL_BAUD:-auto}}"
DETECT_SCRIPT_PRIMARY="/home/nano/slam_ws/detect_lslidar_port.sh"

SERIES_LOWER="${SERIES,,}"

choose_serial_port_interactively() {
	echo "请选择雷达串口:"
	echo "  1) /dev/ttyUSB0"
	echo "  2) /dev/ttyUSB1"
	echo "  3) 使用当前配置 (${SERIAL_PORT})"
	read -r -p "输入选项 [1/2/3, 默认3]: " port_choice

	case "${port_choice}" in
		1)
			SERIAL_PORT="/dev/ttyUSB0"
			;;
		2)
			SERIAL_PORT="/dev/ttyUSB1"
			;;
		""|3)
			;;
		*)
			echo "无效选项，使用当前配置: ${SERIAL_PORT}"
			;;
	esac
}

case "${SERIES_LOWER}" in
	cx)
		LAUNCH_FILE="lslidar_cx_no_rviz.launch"
		EXTRA_ARGS=()
		;;
	ch)
		LAUNCH_FILE="lslidar_ch.launch"
		EXTRA_ARGS=("lidar_model:=${MODEL}")
		;;
	x10)
		LAUNCH_FILE="lslidar_x10.launch"
		EXTRA_ARGS=("lidar_model:=${MODEL}")
		;;
	ls)
		LAUNCH_FILE="lslidar_ls.launch"
		EXTRA_ARGS=("lidar_model:=${MODEL}")
		;;
	*)
		echo "不支持的雷达系列: ${SERIES}"
		echo "可选: cx | ch | x10 | ls"
		exit 1
		;;
esac

if [[ "${CONN_MODE}" == "serial" && "${SERIES_LOWER}" != "x10" ]]; then
	echo "当前脚本仅为 x10 系列提供串口模式。"
	echo "请将 LSLIDAR_SERIES 设置为 x10，或将 LSLIDAR_CONN_MODE 改为 ethernet。"
	exit 1
fi

if [[ "${CONN_MODE}" != "serial" && "${CONN_MODE}" != "ethernet" ]]; then
	echo "不支持的连接模式: ${CONN_MODE}"
	echo "可选: ethernet | serial"
	exit 1
fi

if [[ "${CONN_MODE}" == "serial" && -z "${SERIAL_PORT}" ]]; then
	echo "串口模式下必须提供串口设备，例如 /dev/ttyUSB0"
	exit 1
fi

if [[ "${CONN_MODE}" == "serial" ]]; then
	if [[ "${SERIAL_BAUD}" == "auto" ]]; then
		case "${MODEL}" in
			M10P)
				SERIAL_BAUD="500000"
				;;
			M10|M10GPS|N10Plus)
				SERIAL_BAUD="460800"
				;;
			N10)
				SERIAL_BAUD="230400"
				;;
			*)
				SERIAL_BAUD="0"
				;;
		esac
	fi

	if [[ ! "${SERIAL_BAUD}" =~ ^[0-9]+$ ]]; then
		echo "无效串口波特率: ${SERIAL_BAUD}"
		echo "请使用数字，例如 500000"
		exit 1
	fi

	if [[ -t 0 ]]; then
		choose_serial_port_interactively
	fi

	if [[ "${SERIAL_PORT}" == "auto" ]]; then
		DETECT_SCRIPT=""
		if [[ -x "${DETECT_SCRIPT_PRIMARY}" ]]; then
			DETECT_SCRIPT="${DETECT_SCRIPT_PRIMARY}"
		fi

		if [[ -z "${DETECT_SCRIPT}" ]]; then
			echo "未找到自动识别脚本: ${DETECT_SCRIPT_PRIMARY}"
			echo "请设置 LSLIDAR_SERIAL_PORT 为实际串口，例如 /dev/ttyUSB1"
			exit 1
		fi
		SERIAL_PORT="$("${DETECT_SCRIPT}")"
	fi

	if [[ ! -e "${SERIAL_PORT}" ]]; then
		if [[ "${SERIAL_PORT}" == "/dev/lslidar" ]]; then
			echo "未检测到串口别名 /dev/lslidar，尝试回退到智能识别..."
			if [[ -x "${DETECT_SCRIPT_PRIMARY}" ]]; then
				fallback_port="$("${DETECT_SCRIPT_PRIMARY}" 2>/dev/null || true)"
				if [[ -n "${fallback_port}" && -e "${fallback_port}" ]]; then
					echo "已回退到自动识别端口: ${fallback_port}"
					SERIAL_PORT="${fallback_port}"
				fi
			fi
		fi
	fi

	if [[ ! -e "${SERIAL_PORT}" ]]; then
		echo "串口设备不存在: ${SERIAL_PORT}"
		echo "当前可用串口:"
		ls -1 /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || true
		echo "提示: 可先安装别名规则 -> sudo bash /home/nano/slam_ws/install_serial_alias_rules.sh"
		exit 1
	fi

	EXTRA_ARGS+=("serial_port:=${SERIAL_PORT}")
	EXTRA_ARGS+=("serial_baud_rate:=${SERIAL_BAUD}")
fi

echo "启动 lslidar 驱动..."
echo "  系列     : ${SERIES_LOWER}"
echo "  型号     : ${MODEL}"
echo "  连接方式 : ${CONN_MODE}"
if [[ "${CONN_MODE}" == "serial" ]]; then
	echo "  串口设备 : ${SERIAL_PORT}"
	echo "  串口波特率: ${SERIAL_BAUD}"
else
	echo "  雷达 IP  : ${DEVICE_IP}"
	echo "  MSOP端口 : ${MSOP_PORT}"
	echo "  DIFOP端口: ${DIFOP_PORT}"
fi

roslaunch lslidar_driver "${LAUNCH_FILE}" \
	device_ip:="${DEVICE_IP}" \
	msop_port:="${MSOP_PORT}" \
	difop_port:="${DIFOP_PORT}" \
	"${EXTRA_ARGS[@]}"
