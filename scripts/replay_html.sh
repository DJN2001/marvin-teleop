#!/usr/bin/env bash
# 把遥操轨迹做成网页回放 artifacts/marvin/replay.html（只读，不动手臂；真机回放用 playback.sh）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.replay "$@"
