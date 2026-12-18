#!/usr/bin/env bash
# 回放一次遥操轨迹。不带参数=只打印计划（离线）；加 --enable-motion 才真机回放（会动，手放急停上；先退出遥操/MarvinPlatform）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.playback "$@"
