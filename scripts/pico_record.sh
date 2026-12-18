#!/usr/bin/env bash
# 录 PICO 手柄数据（只读，不动手臂），例：bash scripts/pico_record.sh --source pico --side right --seconds 30
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.record "$@"
