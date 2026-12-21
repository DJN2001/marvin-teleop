#!/usr/bin/env bash
# 图形界面：遥操脚本 + LeRobot 数据采集。--demo 用假相机、假遥操状态试界面（不连任何设备）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
py -m teleop_gui "$@"
