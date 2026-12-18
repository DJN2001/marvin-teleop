#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m offline_preview.demo "$@"
