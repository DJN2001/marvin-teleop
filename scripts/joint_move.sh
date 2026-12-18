#!/usr/bin/env bash
# 关节空间移动（会动）：--to "90,90,-90,-90,0,0,0" [--arm A|B]，或 --joint N --delta-deg D。手放急停上。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.joint_move "$@"
