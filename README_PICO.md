# PICO/VR 使用说明

本工程沿用原有 PICO 读取、滤波和 Grip 参考系功能。默认使用右手柄，
可用 `--side left` 切换左手柄。配置在 `config/pico.json`。

在本目录运行以下命令；VS Code F5 提供对应入口。

```bash
# 模拟输入，验证预览链路，不连接任何设备
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.preview --source fake --scenario normal

# 只记录真实 PICO 数据，不创建机械臂模型
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.record --source pico --side right --seconds 30

# 真实 PICO 输入 + 旧 NERO 离线参考模型
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.preview --source pico --side right --seconds 30

# 用模拟输入测试原始 VR 记录功能
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m pico_vr.record --source fake --scenario normal
```

真实 PICO 读取前需启动 XRoboToolkit PC 服务并连接头显。默认单次读取 30 秒，
`--seconds` 调整时长，Ctrl+C 结束。模拟输入按完整场景输出，`--seconds` 只作用于真实输入。

`record` 输出到 `artifacts/vr/*-input.jsonl`，也可用 `--output 路径` 指定输出文件。
每帧包含 `time_s`、`controller` 和 `headset_pose_xyzw`；`controller` 包括源时间戳、
本地接收时刻、位置、xyzw 四元数、Grip、Trigger、追踪/连接状态和 A/X 按键。
此记录器只保存输入，`--output` 指向已有文件时会覆盖该文件。

记录可以交给离线参考回放：

```bash
env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python -m offline_preview.demo --replay artifacts/vr/实际文件名-input.jsonl --output artifacts/replayed
```

该回放使用原始手柄坐标和参考模型的默认映射，不包含 `PicoPreviewController` 的头显参考系处理。
PICO 参考预览则使用 `pico_vr.preview`，轨迹写入 `artifacts/pico/*-trace.jsonl`。

预览操作规则：启动先松开 Grip，再按住开始跟随；松开冻结，重新握持建立新参考。
头显偏航在握持那一帧锁定，握持期间转头不改变参考系。
输入异常后需要松开并重新握持。Trigger 只是抽象开合值，A/X 只记录按键状态，
当前没有回零或夹爪实机输出。

`config/reference_preview.json` 保留旧工程为 NERO 调整的方向、比例、起始姿态和限值，
仅为保持旧模型预览可用；新机械臂需要重新确认这些参数。
SDK 返回全零手柄位姿按未追踪处理、时间戳作为新鲜度依据等假设沿用原工程，尚需真实 PICO 验证。

新工程目录、文件来源和后续机械臂接入说明见 [README.md](README.md)。

## 用 USB 线连头显（adb，代替 Wi-Fi）

PC 服务（`/opt/apps/roboticsservice`）在本机监听 TCP 63901，头显上的 XRoboToolkit 客户端连它发送位姿；
Python 端（`pico_vr/xr_source.py`）只连本机 PC 服务 `127.0.0.1:60061`，与头显怎么连无关，不用改。

```bash
bash scripts/pico_adb.sh          # adb reverse tcp:63901 tcp:63901，并检查头显上 127.0.0.1:63901 能否连到 PC 服务
bash scripts/pico_adb.sh status   # 设备、隧道、PC 服务，以及头显当前是经 USB 还是经网络连上的
bash scripts/pico_adb.sh off      # 拆掉隧道
```

然后在头显的 XRoboToolkit 里把 PC 地址填 `127.0.0.1` 并重新连接；`status` 显示“经 USB”才算切换成功。
前提：头显已开 USB 调试并授权本机（`adb devices` 显示 `device`）。拔线、头显重启或 adb 服务重启后要重新运行。
2026-12-18 本机：PICO 4 Ultra（A9210，序列号 PA921DMGJ8290395G），客户端 com.xrobotoolkit.client 1.1.1；
隧道已验证能通，**客户端改填 127.0.0.1 后的实际数据流还没验证**（当时它仍经 Wi-Fi 192.168.1.2 连着）。
