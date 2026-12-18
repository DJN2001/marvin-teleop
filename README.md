# marvin-teleop

PICO VR 手柄遥操作天机 Marvin M6S CCS-696 双臂（右手柄→右臂 B，左手柄→左臂 A）。
由 `pico-teleop-marvin` 摘出遥操部分而成，来源与文件清单见 [COPY_MANIFEST.json](COPY_MANIFEST.json)。

## 运行

```bash
python -m unittest discover -s tests            # 测试，不连真机
bash run_marvin.sh                              # 模拟
bash run_marvin.sh --source pico --seconds 30   # 真实 PICO，离线预览（不动手臂）
bash run_marvin.sh --source pico --enable-motion  # 实机遥操（关节阻抗，默认）：会使能并动，手放在急停上
bash run_marvin.sh --source pico --enable-motion --servo-mode position  # 位置模式遥操：刚性跟随，负重不下垂
bash read_marvin_log.sh                         # 读运行日志
```

`python` 指 `env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python`（CPython 3.10，numpy / scipy / PyYAML，见 requirements.txt）。
PICO 数据服务见 [README_PICO.md](README_PICO.md)。

## 模块

| 文件 | 作用 |
|---|---|
| `marvin_arm/drive.py` | 入口：模拟、PICO 预览、实机遥操主循环 |
| `marvin_arm/control.py` | `ArmSession`：Grip 交互、PICO 位姿→目标位姿→逆解→限速、跟踪误差保护 |
| `marvin_arm/robot.py` | `MarvinBackend` / `MarvinRobot`：SDK 封装、使能前核对、关节阻抗、保持/下伺服、扭矩保护 |
| `marvin_arm/left_arm.py` | 左臂遥操通道（与右臂共用连接，一起使能、一起停） |
| `marvin_arm/companion.py` | 不遥操时左臂只回起始姿态 |
| `marvin_arm/model.py` `sdk.py` `settings.py` | 运动学/逆解、SDK 加载与校验、配置读取 |
| `marvin_arm/grip_log.py` `runtime_io.py` `trace_report.py` `replay.py` `read_log.py` | 日志、轨迹、报告、网页回放 |
| `marvin_arm/joint_move.py` `servo_off.py` | 关节空间移动（回起始姿态，`--servo-mode`）、安全下伺服 |
| `marvin_arm/brake.py` | 强制松闸 / 抱闸（`brake release` 或 `brake hold`，会让手臂失去保持力） |
| `marvin_arm/inspect.py` `diagnose.py` | 只读检查 SDK、只读诊断控制器 |
| `pico_vr/` | PICO 手柄读取、头显参考系、滤波、录制 |
| `offline_preview/` | 离线模型、控制器、场景与预览页 |
| `config/` | `marvin.json`（DH/限位）、`marvin_speed.yaml`（速度/阻抗/工具）、`pico.json` |
| `vendor/marvin_sdk_100343014/` | 天机 SDK 原样副本 |

## 没带过来的

哑铃动作（`exercise*`、`dumbbell`、`payload`、`clearance`）、负载辨识（`load_ident`）、探测（`servo_probe`）、网页面板（`panel*`）以及对应测试。需要时到 `pico-teleop-marvin` 里取。
