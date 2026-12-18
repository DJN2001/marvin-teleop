#!/usr/bin/env bash
# 离线演示（不连任何硬件）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m offline_preview.demo "$@"
