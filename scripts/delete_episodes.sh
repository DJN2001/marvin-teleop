#!/usr/bin/env bash
# 从 LeRobot 数据集里删掉已转换的片段（在 lerobot 环境里运行）：生成一份不含它们的新数据集，检查后替换（永久删除，不留备份）。
#   bash scripts/delete_episodes.sh --name 名字 --episodes 7 [8 ...]
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/_env.sh"
lerobot_py="$(py -c 'import yaml; print(yaml.safe_load(open("config/collect.yaml"))["lerobot_python"])')"
exec env -u PYTHONPATH SVT_LOG="${SVT_LOG:-1}" "$lerobot_py" -m data_collect.delete "$@"
