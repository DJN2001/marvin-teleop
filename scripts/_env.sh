# 被其他脚本 source：进入工程根目录，定义 py（nero_vr 环境，去掉 PYTHONPATH）。
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$project_dir"
py() { env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python "$@"; }
