#!/usr/bin/env bash
# 跑全部测试（假 SDK、假控制器，不连真机）。
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m unittest discover -s tests "$@"
