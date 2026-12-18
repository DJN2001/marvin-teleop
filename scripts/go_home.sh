#!/usr/bin/env bash
# 回起始姿态（会动，手放急停上）。默认右臂 B；bash scripts/go_home.sh --arm A 回左臂。
# 起始姿态取自 config/marvin_speed.yaml 的 home_deg / left_home_deg（改了那里要同步改这里）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
target="90, 90, -90, -90, 0, 0, 0"
for a in "$@"; do [[ "$a" == "A" ]] && target="90, -90, -90, -90, 0, 0, 0"; done
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.joint_move --to "$target" "$@"
