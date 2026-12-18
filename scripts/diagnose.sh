#!/usr/bin/env bash
# 只读诊断控制器，写 artifacts/marvin/diagnose.json（需要 UDP 4730 空闲）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.diagnose "$@"
