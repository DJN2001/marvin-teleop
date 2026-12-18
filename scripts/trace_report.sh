#!/usr/bin/env bash
# 遥操轨迹报告（只读），默认最近一次。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.trace_report "$@"
