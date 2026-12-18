#!/usr/bin/env bash
# 强制松/抱闸（会动/有风险）：brake.sh release [--arm A|B]（手臂会在重力下掉，先扶住）；brake.sh hold 立刻抱闸。详见 CLAUDE.md。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.brake "$@"
