#!/usr/bin/env bash
# 把 data/raw/<名字>/ 的原始片段转成 LeRobot 数据集 data/lerobot/<名字>/（在 lerobot 环境里运行，Python 3.12）。
#   bash scripts/convert_dataset.sh [--name 名字] [--keep-raw-images]
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
lerobot_py="$(py -c 'import yaml; print(yaml.safe_load(open("config/collect.yaml"))["lerobot_python"])')"
exec env -u PYTHONPATH SVT_LOG="${SVT_LOG:-1}" "$lerobot_py" -m data_collect.convert "$@"
