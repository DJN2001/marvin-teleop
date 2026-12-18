#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd -- "$project_dir"
exec env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m marvin_arm.read_log "$@"
