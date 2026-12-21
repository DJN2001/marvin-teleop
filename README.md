# marvin-teleop

PICO VR 手柄遥操作天机 Marvin M6S CCS-696 双臂（右手柄→右臂 B，左手柄→左臂 A）。
由 `pico-teleop-marvin` 摘出遥操部分而成，来源与文件清单见 [COPY_MANIFEST.json](COPY_MANIFEST.json)。

## 运行

```bash
bash scripts/run_tests.sh                       # 测试，不连真机
bash scripts/run_marvin.sh                              # 模拟
bash scripts/run_marvin.sh --source pico --seconds 30   # 真实 PICO，离线预览（不动手臂）
bash scripts/run_marvin.sh --source pico --enable-motion  # 实机遥操（关节阻抗）：先夹爪回零，再使能并动，手放在急停上
bash scripts/run_marvin.sh --source pico --enable-motion --no-gripper  # 不连夹爪
bash scripts/run_marvin.sh --source pico --enable-motion --servo-mode position  # 位置模式（刚性跟随，默认是阻抗）；界面 ② 的「模式」下拉同样
bash scripts/read_marvin_log.sh                         # 读运行日志
python -m marvin_arm.playback                   # 离线：最近一次实机遥操的回放计划（不动手臂）
python -m marvin_arm.playback --enable-motion   # 实机回放最近一次遥操路径（会动，夹爪按原时刻开合；--speed 0.5 慢放）
```

`python` 指 `env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python`（CPython 3.10，numpy / scipy / PyYAML，见 requirements.txt）。
PICO 数据服务见 [README_PICO.md](README_PICO.md)；头显用 USB 线代替 Wi-Fi：`bash scripts/pico_adb.sh`（见 README_PICO.md 末尾）。夹爪需要 pyserial（`nero_vr` 环境里还没装：`pip install pyserial`）。

## 脚本（`scripts/`，都是 `bash scripts/xxx.sh [参数]`，在任何目录下都能运行）

| 脚本 | 作用 | 动手臂？ |
|---|---|---|
| `gui.sh [--demo]` | **图形界面**：遥操脚本按钮 + LeRobot 数据采集（见下面「数据采集」）；`--demo` 假相机、假遥操状态 | 界面里红色按钮会动 |
| `convert_dataset.sh [--name 名字]` | 原始片段 → LeRobot 数据集（lerobot 环境） | 否 |
| `delete_episodes.sh --name 名字 --episodes N...` | 从 LeRobot 数据集里删已转换的片段（重新生成并替换，**永久删除、不留备份**；界面里选中片段点「删除所选」就是它） | 否 |
| `run_marvin.sh` | 遥操：无参数=模拟；`--source pico` 离线预览；`--source pico --enable-motion` 实机 | 仅带 `--enable-motion` |
| `playback.sh` | 回放一次遥操轨迹：无参数=打印计划；`--enable-motion` 真机回放 | 仅带 `--enable-motion` |
| `go_home.sh [--arm A] [--servo-mode position]` | 回起始姿态（默认右臂 B；默认阻抗模式，`--servo-mode position` 用位置模式） | **会动** |
| `joint_move.sh` | 关节空间移动（`--to ...` 或 `--joint N --delta-deg D`） | **会动** |
| `servo_off.sh [--arm A\|B\|both]` | 安全下伺服（默认右臂 B；已是状态 0 的不发指令） | 发指令 |
| `brake.sh release\|hold` | 强制松闸/抱闸 | **有风险**，见 CLAUDE.md |
| `load_ident.sh` | 负载辨识（`plan`/`identify` 离线，`collect` 会动） | `collect` 会动 |
| `diagnose.sh` | 只读诊断控制器 | 否 |
| `check_sdk.sh` | 检查 SDK | 否 |
| `trace_report.sh` | 遥操轨迹报告 | 否 |
| `replay_html.sh` | 轨迹网页回放（`artifacts/marvin/replay.html`） | 否 |
| `read_marvin_log.sh` | 读 Grip 日志 | 否 |
| `run_demo.sh` | 离线演示 | 否 |
| `run_tests.sh` | 全部测试 | 否 |
| `pico_adb.sh [on\|status\|off]` | PICO 经 USB（adb）连接 | 否 |
| `pico_record.sh` / `pico_preview.sh` | 录 / 预览 PICO 手柄数据 | 否 |

## 数据采集（LeRobot ACT）

`bash scripts/gui.sh` 打开窗口（PySide6，按桌面缩放清晰显示）。上面是三路相机预览；右侧栏按使用顺序是
**① 相机 → ② 遥操 → ③ 数据集与任务**，预览下面是 **④ 录制**（状态、进度、录制前检查），最下面是片段列表和运行日志。
② 里是开始遥操 / 停止、「连接夹爪」开关、控制器连通（ping）和「读取状态」、两臂的**松闸 / 抱闸**（松闸先确认已扶住手臂），回起始姿态、下伺服、PICO 工具在「更多」里；同一时间只跑一个，「停止」= Ctrl+C。
按 LeRobot 0.6.2 `lerobot-record` 的默认值录：**30 fps、图像 640x480 RGB、存成视频**；每段**不设时间上限**（用户 2026-12-19），空格停止后弹窗问你保存还是丢弃；磁盘剩余 <5 GB 自动停。

1. 「识别相机」→ 两台 D405、一台 Gemini 335 按类型自动绑定到 `cam_left_wrist` / `cam_right_wrist` / `cam_high`
   （两台 D405 谁左谁右是猜的：打开相机看预览，不对就点「左右腕交换」）；绑定存在 `config/camera_serials.json`。
   **曝光**（画面发白时调）：打开相机后，卡片里每台相机有「自动」勾选和曝光、增益两根滑块，边看预览边调，立刻生效；勾着「自动」就是相机自己调（滑块旁的灰色数字是它当前选的值）。调好点「保存曝光」，写进 `config/camera_controls.json`，之后每次打开相机自动套用；「恢复自动」把三台都改回自动。录制中滑块锁住（一段里曝光不变），每段 `episode.json` 里记着当时的曝光设置。没保存过就是相机默认的自动曝光。D405 的曝光单位是 100 µs，范围由相机自己报；曝光的 −/+ 每次 50。**D405 的增益调不了**（固件 5.15.1.55 在出图时对增益的读写都报 `RS2_USB_STATUS_PIPE`，2026-12-21 两台实测），所以两台 D405 只有曝光滑块，增益行灰着；Gemini 曝光、增益都能调。
2. 「打开相机」，再在 ② 启动遥操（GUI 自动加 `--publish-state`，每个控制周期把两臂关节和夹爪状态发到 UDP 127.0.0.1:47300）。
3. ③ 填数据集名（下拉里是已有的数据集，可以接着录）和任务，④ 显示「就绪」后：**空格**开始录；再按**空格**（或「停止录制」）暂停，弹窗问「保存 / 丢弃 / 稍后决定」，选之前什么都不写、不删（录制中没有保存和丢弃键，防误触）；选「稍后决定」片段停在「已停止」，用卡片里的「保存」「丢弃」按钮。遥操停了（状态 1 s 没更新）、磁盘不足会自己停并弹同样的窗。
4. 保存后在后台（`nice 10`）转换成 LeRobot 数据集；也可以点「转换为 LeRobot 数据集」或 `bash scripts/convert_dataset.sh`。
5. 片段列表在窗口右上角的「片段列表」按钮可以收起 / 展开（只是藏起来，不影响录制和转换）。选中片段点「删除所选」：没转换的直接删；**已转换的会从 LeRobot 数据集里重新生成一份不含它们的数据集再替换**（后面的段号前移，视频重新编码要几十秒到几分钟，后台进行），旧数据集直接删掉，不留备份。命令行：`bash scripts/delete_episodes.sh --name 名字 --episodes 7`（编号是列表里「LeRobot」列的段号）。

**回放采集**（2026-12-21，物体位置固定时用）：先在实机遥操下正常录一段满意的示范并保存；在片段列表里选中它，点「回放采集…」，选次数和速度。每一次：手臂从现在的位置走到示范的起点，重复示范的关节轨迹和夹爪开合，到终点后停止录制，弹窗问「保存 / 丢弃 / 稍后决定」；手臂随后保持、下伺服（抱闸），界面停下来等你把物体放回原位，**按空格（或「继续下一次」）才开始下一次**。丢弃的那次不算数，会重做；回放中途出错或点了「结束回放采集」，这一次丢弃并结束。每次回放录成数据集里的一段（`episode.json` 里有 `replay` 记录是回放第几次），和遥操录的格式一样。手臂模式用 ② 里选的（阻抗 / 位置），夹爪按 ② 的「连接夹爪」勾选。**只有实机遥操录的、并且是这个版本之后录的示范才能回放**（`episode.json` 的 `source` 记着它对应的遥操轨迹 `artifacts/marvin/drive-*.jsonl` 和时间范围）；回放录出来的段不能再当示范。命令行：`bash scripts/playback.sh --trace <drive-*.jsonl> --from-time T0 --to-time T1 --arms both --enable-motion [--servo-mode position] [--publish-state HOST:PORT]`。

每帧内容（`data_collect/features.py`，左臂在前，ALOHA 双臂的惯例）：

| 键 | 内容 |
|---|---|
| `observation.state` (16) | 左 J1–J7 实测（度）、左夹爪（0 张开 / 1 闭合），右 J1–J7 实测、右夹爪 |
| `action` (16) | 左 J1–J7 指令（度，遥操这个周期发给关节阻抗的值）、左夹爪指令，右同 |
| `observation.images.cam_high` / `cam_left_wrist` / `cam_right_wrist` | RGB 480x640x3，视频 |

夹爪状态 = 夹爪最后一次接受的开合指令，夹爪动作 = 操作者最后按出的开合；离线预览（没有实测关节）时 state 用指令值，片段列表会提醒。
每帧取三台相机的最新图像和最新遥操状态（和 LeRobot 的 record 一样），各自“多旧”逐帧记在 `frames.npz`，过期/重复帧超过 5% 时保存时提醒。

目录：`data/raw/<名字>/episode_000000/`（`episode.json`、`frames.npz`、`images/<相机>/*.png`，转换成功并核对帧数后 PNG 删除）、
`data/lerobot/<名字>/`（LeRobot v3 数据集，`repo_id` = `local/<名字>`，拷到训练机直接用 `--dataset.root` 指过去）。`data/` 不进 git。
LeRobot 要 Python ≥3.12，所以录制在 `nero_vr`（3.10）、转换在 `~/miniforge3/envs/lerobot`（LeRobot 源码 `~/下载/lerobot-main`，0.6.2）。

### 相机

- D405：`pyrealsense2`，由 `third_party/librealsense`（v2.59.2，RSUSB 后端，不用打内核补丁）编译装进 `nero_vr`。
- Gemini 335：`pyorbbecsdk`（pip `pyorbbecsdk2`，已装在 `nero_vr`），C++ SDK 在 `third_party/OrbbecSDK_v2`。
- 两种都要 udev 规则，否则普通用户打不开（Orbbec 报 `openUsbDevice failed`），需要 sudo，装一次：
  ```bash
  sudo cp ~/miniforge3/envs/nero_vr/lib/python3.10/site-packages/pyorbbecsdk/shared/99-obsensor-libusb.rules /etc/udev/rules.d/
  sudo cp third_party/librealsense/config/99-realsense-libusb.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
  然后拔插相机。

## 手柄按键

| 按键 | 作用 |
|---|---|
| Grip（按住） | 该臂跟随手柄；松开保持 |
| 右 **B** / 左 **Y** | 该臂回起始姿态（回到后松开 Grip 再按住才跟随） |
| 右 **A** / 左 **X** | 该臂的夹爪：第一次闭合（限流夹持），再按张开，交替 |

## 负载辨识

```bash
python -m marvin_arm.load_ident plan [--arm A]                  # 离线：起点、峰值速度、扫过的空间
python -m marvin_arm.joint_move [--arm A] --to "起点"             # 会动：走到起点
python -m marvin_arm.load_ident collect --label load [--arm A]   # 会动：PVT 快速运动约 20 s（带工具）
python -m marvin_arm.load_ident collect --label noload [--arm A] # 会动：同一轨迹（拆掉工具）
python -m marvin_arm.load_ident identify [--arm A]               # 离线：工具质量、质心、惯量
```

结果写进 `config/marvin_speed.yaml` 的 `tool.A` / `tool.B`（质量 kg、质心 mm）。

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
| `marvin_arm/playback.py` | 在真机上重放一次遥操轨迹（`--enable-motion`），默认只打印计划 |
| `marvin_arm/joint_move.py` `servo_off.py` | 关节空间移动（回起始姿态）、安全下伺服 |
| `marvin_arm/brake.py` | 强制松闸 / 抱闸（`brake release` 或 `brake hold`，会让手臂失去保持力） |
| `marvin_arm/gripper.py` | 两只 LZ 夹爪：启动回零、A/X 开合、后台线程独占串口 |
| `marvin_arm/load_ident.py` | 负载辨识（天机激励轨迹 PVT，左右臂） |
| `marvin_arm/inspect.py` `diagnose.py` | 只读检查 SDK、只读诊断控制器 |
| `marvin_arm/state_stream.py` | 遥操状态 UDP 广播（`drive --publish-state`）和接收 |
| `cameras/` | 相机线程：D405（pyrealsense2）、Gemini 335（pyorbbecsdk）、假相机 |
| `data_collect/` | `features.py` 每帧向量定义、`recorder.py` 30 fps 录原始片段、`convert.py` 转 LeRobot、`delete.py` 从数据集里删片段（都在 lerobot 环境） |
| `teleop_gui/` | PySide6 界面：`app.py` 主窗口、`camera_panel.py` ① 相机和预览、`teleop_panel.py` ② 遥操、`collect_panel.py` ③ 数据集 ④ 录制和片段表、`actions.py` 按钮清单、`theme.py` 样式、`widgets.py` 小部件 |
| `pico_vr/` | PICO 手柄读取、头显参考系、滤波、录制 |
| `offline_preview/` | 离线模型、控制器、场景与预览页 |
| `config/` | `marvin.json`（DH/限位）、`marvin_speed.yaml`（速度/阻抗/工具/夹爪）、`pico.json`、`collect.yaml`（数据采集）、`camera_serials.json`（GUI 写的相机绑定） |
| `third_party/` | `librealsense` 源码（编译 pyrealsense2）、`OrbbecSDK_v2` |
| `vendor/marvin_sdk_100343014/` | 天机 SDK 原样副本 |
| `vendor/lzgripper/` | LZ 夹爪 SDK 原样副本（来自 `~/lz_gripper`） |

## 没带过来的

哑铃动作（`exercise*`、`dumbbell`、`payload`、`clearance`）、探测（`servo_probe`）、网页面板（`panel*`）以及对应测试。需要时到 `pico-teleop-marvin` 里取。
