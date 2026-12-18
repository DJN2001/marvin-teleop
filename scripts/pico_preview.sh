#!/usr/bin/env bash
# PICO 参考预览（不动手臂），例：bash scripts/pico_preview.sh --source pico --side right --seconds 30
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.preview "$@"
