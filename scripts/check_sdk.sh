#!/usr/bin/env bash
# 检查 SDK（只读，不连控制器）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.inspect --check-sdk "$@"
