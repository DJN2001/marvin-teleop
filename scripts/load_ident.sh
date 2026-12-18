#!/usr/bin/env bash
# 负载辨识：plan/identify 离线；collect 会让手臂快速运动约 20 s（急停在手边、周围空着）。详见 CLAUDE.md。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.load_ident "$@"
