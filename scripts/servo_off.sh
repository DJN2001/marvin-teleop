#!/usr/bin/env bash
# 安全下伺服（会向控制器发指令：先原地保持，再切状态 0）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.servo_off "$@"
