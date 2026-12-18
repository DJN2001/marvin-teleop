#!/usr/bin/env bash
# 遥操（drive）。不带参数=模拟；--source pico 离线预览；--source pico --enable-motion 实机（会动，手放急停上）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.drive "$@"
