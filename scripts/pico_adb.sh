#!/usr/bin/env bash
# PICO 头显经 USB 线（adb）连 XRoboToolkit PC 服务，不走 Wi-Fi。不碰机械臂。
#
#   bash scripts/pico_adb.sh            # 建立 USB 隧道（adb reverse tcp:63901），并检查
#   bash scripts/pico_adb.sh status     # 只看：设备、隧道、PC 服务、头显当前连的是哪个地址
#   bash scripts/pico_adb.sh off        # 拆掉隧道
#
# 原理：PC 服务（/opt/apps/roboticsservice，RoboticsServiceProcess）在本机监听 TCP 63901，头显上的
# XRoboToolkit 客户端（com.xrobotoolkit.client）连它发手柄/头显位姿。adb reverse 让头显上的
# 127.0.0.1:63901 经 USB 转到本机 63901。之后在头显的 XRoboToolkit 里把 PC 地址填 127.0.0.1 再连接，
# 数据就走 USB；Python（pico_vr/xr_source.py）照旧连本机 PC 服务 127.0.0.1:60061，不用改。
# 拔线、头显重启或 adb 服务重启后隧道会丢，重新运行本脚本。
set -euo pipefail
PORT=63901
SERIAL="${PICO_SERIAL:-}"

pick_device() {
    if [[ -z "$SERIAL" ]]; then
        mapfile -t devices < <(adb devices | awk 'NR>1 && $2=="device" {print $1}')
        if (( ${#devices[@]} == 0 )); then
            echo "没有找到已授权的 adb 设备。检查：USB 线已插、头显开机、头显里已允许 USB 调试（adb devices 应显示 device）。" >&2
            adb devices -l >&2
            exit 1
        fi
        if (( ${#devices[@]} > 1 )); then
            echo "有多台 adb 设备：${devices[*]}；用 PICO_SERIAL=序列号 bash scripts/pico_adb.sh 指定一台。" >&2
            exit 1
        fi
        SERIAL="${devices[0]}"
    fi
    ADB=(adb -s "$SERIAL")
    echo "设备：$SERIAL（$("${ADB[@]}" shell getprop ro.product.model | tr -d '\r')，$("${ADB[@]}" shell getprop ro.product.name | tr -d '\r')）"
}

status() {
    if ss -tln | grep -q ":$PORT\b"; then
        echo "PC 服务：在监听 TCP $PORT"
    else
        echo "PC 服务：没在监听 TCP $PORT —— 先启动 XRoboToolkit PC 服务（/opt/apps/roboticsservice/runService.sh）" >&2
    fi
    if "${ADB[@]}" reverse --list | grep -q "tcp:$PORT tcp:$PORT"; then
        echo "USB 隧道：已建立（头显 127.0.0.1:$PORT → 本机 $PORT）"
    else
        echo "USB 隧道：没有"
    fi
    local peer
    peer=$(ss -tn state established "( sport = :$PORT )" | awk 'NR>1 {print $4}' | head -1)
    case "$peer" in
        "") echo "头显连接：现在没有客户端连着 PC 服务" ;;
        *127.0.0.1*) echo "头显连接：经 USB（对端 $peer）" ;;
        *) echo "头显连接：经网络（对端 $peer）——要走 USB，在头显的 XRoboToolkit 里把 PC 地址改成 127.0.0.1 后重新连接" ;;
    esac
}

pick_device
case "${1:-on}" in
    on)
        "${ADB[@]}" reverse "tcp:$PORT" "tcp:$PORT" >/dev/null
        if "${ADB[@]}" shell "echo | toybox nc -w 2 127.0.0.1 $PORT >/dev/null 2>&1"; then
            echo "检查：头显上 127.0.0.1:$PORT 能连到本机 PC 服务"
        else
            echo "检查：头显上 127.0.0.1:$PORT 连不上（PC 服务没开？）" >&2
        fi
        status
        ;;
    status) status ;;
    off)
        "${ADB[@]}" reverse --remove "tcp:$PORT" 2>/dev/null || true
        echo "USB 隧道已拆除"
        ;;
    *) echo "用法：bash scripts/pico_adb.sh [on|status|off]" >&2; exit 2 ;;
esac
