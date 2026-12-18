# marvin-teleop

PICO VR 手柄遥操作天机 Marvin M6S CCS-696 双臂：**右手柄→右臂（B），左手柄→左臂（A）**。
从 `/home/robot/pico-teleop-marvin`（2026-12-18）**只摘出遥操相关部分**：哑铃动作、网页面板、探测脚本都没带过来；连接、使能、下伺服、松/抱闸（`brake.py`）、负载辨识（`load_ident.py`，加了左臂）都带了。
**用户 2026-12-18 的要求**：遥操只用关节阻抗（位置模式已删）；右手柄 **B** / 左手柄 **Y** 回起始姿态；右手柄 **A** / 左手柄 **X** 开合该臂的 LZ 夹爪（第一次闭合、第二次张开）；夹爪地址左 1、右 2。
本工程是独立的拷贝，不 import 原工程；两边各自演进，原工程的 `CLAUDE.md` 里有更多现场历史（左臂 J7、负载辨识、哑铃等）。
机器和环境见 `~/.claude/CLAUDE.md`。说明见 [README.md](README.md)。

## 会让真机动或改变手臂状态的命令：未经用户明确要求不要运行

- `bash scripts/run_marvin.sh --source pico --enable-motion [--no-gripper]`：**程序自己使能**（状态 3、关节阻抗），没有确认提示。**使能手臂之前先让两只夹爪回零**（手指张开→闭合撞限位→张开，会动夹爪），夹爪打不开串口、无应答、报故障或回零行程不足都不使能任何手臂；`--no-gripper` 这次不连夹爪。
- `python -m marvin_arm.joint_move --to ... [--arm A|B]`：使能并动（回起始姿态用）。
- `python -m marvin_arm.playback --enable-motion [--trace FILE|latest] [--speed 0.1..2] [--from-s S --to-s S] [--arms auto|both|right|left] [--no-gripper]`：**把一次实机遥操的轨迹（`artifacts/marvin/drive-*.jsonl`，默认最近一次真的动过手臂的）在真机上重放一遍**，会使能并动。不带 `--enable-motion` 只离线打印计划（时长、峰值关节速度、软限位、夹爪事件），不连控制器。流程：检查（状态、软限位、从当前姿态到轨迹起点的接近路径：总转角 ≤120°、离安装面、下摆）→ 夹爪先回零 → 先左后右使能 → 斜坡走到起点 → 停稳（≤2°）→ 按录制的关节指令 10 ms 一步重放，A/X 夹爪在原来的时刻开合 → 停 1 s → 先收左臂再收右臂。没动过的臂（关节范围 <0.5°）自动跳过；录制峰值超过 0.8 rad/s 时自动降速（低于 0.3 倍就拒绝）；跟踪误差 6.9° 停机；控制器卡顿时路径时钟不跳步。结果和与原次实测的偏差写 `artifacts/marvin/playback-*.json`。**只在假控制器上验证过（2026-12-18，两条真实轨迹 275 s / 202 s 走完），真机没跑过**；接近起点的过程两条臂之间没有互撞保护。
- `python -m marvin_arm.load_ident collect --label load|noload [--arm A|B] [--speed 0.1..1]`：**负载辨识，让该臂以 PVT 模式快速运动约 20 s**（天机自带激励轨迹，B 用 `..._Right.fmv`、A 用 `..._Left.fmv`，原样；关节峰值 100–150°/s、腕部加速度 800°/s²，手会扫到肩部下方约 0.67 m、外侧约 1.1 m），只在用户明确要求、急停在手边、周围空着时运行；先 `plan --arm X`（离线）看起点和扫过的空间，再 `joint_move [--arm A] --to 起点`。运行中偏离 6°、速度超计划 1.3 倍、扭矩超额定 80%、状态变化都会停。需要带工具和不带工具各跑一次全速，`identify --arm X`（离线）才算得出；结果在 `artifacts/marvin/load_ident/`（左臂目录名带 `A-`）。右臂 B 2026-11-05 在原工程跑通过（带手；手拆不下来，没有不带手那次，所以原工程改用静态拟合，见原工程 CLAUDE.md）；**左臂 A 的 PVT 轨迹在真机上没跑过**，而且左臂下面有桌子（原工程记录：home 时手离桌面约 12 cm，轨迹会把手带到桌面下 24 cm），跑之前先确认桌子已撤或用原工程的静态法。
- `python -m marvin_arm.brake release [--arm A|B]`：**强制松闸**（BRAKx=2），手臂失去保持力会在重力下掉下来，只在用户明确要求、并说明已扶住手臂时运行；倒计时 5 s 内 Ctrl+C 取消；之后保持连接并显示关节读数，Ctrl+C / 到 `--seconds` / 读不到数据都会强制抱闸（BRAKx=1）。`brake hold`：立刻强制抱闸。只在状态 0 且无错误时松闸；进程被强杀闸可能一直开着，要立刻 `brake hold`。真机上还没跑过，读回值是否与写入一致没验证；MarvinPlatform 要求松/抱闸前确认伺服参数是 166 混合控制模式，程序检查不了。
- `python -m marvin_arm.servo_off`：先原地保持、再切状态 0，仍会向控制器发指令。

不会动手臂：`bash scripts/run_marvin.sh`（模拟）、`--source pico --seconds N`（不带 `--enable-motion`，离线预览）、
`python -m marvin_arm.inspect --check-sdk`、`python -m marvin_arm.diagnose`（只读，需要 UDP 4730 空闲）、`trace_report`、`replay`、测试。

## 安全约定（改代码时不能破坏）

- 使能前全部满足才进入阻抗：状态 0 且无错误、7 个伺服错误码全 0、机型 1017 / 7 轴 / 控制器 ≥ 100343、`config/marvin.json` 的 DH、法兰、限位与控制器逐项一致、额定扭矩有效。
  然后先写入保持指令（等于实测关节）、阻抗参数和工具参数（`tool`）并**读回核对**，再切状态；不一致就不切。
- **两条臂一起使能、一起停**（`runtime.teleop_left_arm: true`）：右手柄 B 键回右臂起始姿态，左手柄 Y 键回左臂起始姿态，各自 Grip 跟随。
  `marvin_arm/left_arm.py` 的 `LeftChannel` 与右臂共用同一个连接（控制器只接受一个 UDP 客户端，`MarvinBackend.companion()`），由右臂的后端持有并负责断开：
  **退出时必须先收左臂（保持、下伺服）再收右臂**（有测试固定这个顺序）。任一条臂出错，两条一起停；启动时先检查两臂，任何一项不过就什么都不使能，且先使能左臂、再使能右臂。
  使能完两条臂后、进循环前要 `rearm()` 两臂的发送看门狗（右臂使能要几百毫秒，否则左臂报 `Command loop stalled`）。
  **两条臂之间没有互撞保护**：两只手的活动范围不要重叠到身体中线。
- 退出顺序：先在实测位置保持，再切状态 0（抱闸），再断开；任一步出错也继续。**不要去掉 `MarvinBackend._send` 里对 `clear_set` 的重试**（SDK 的 `send_cmd` 只是排队，连发两批会丢第二批）。
- 跟踪误差超 `teleop.max_tracking_error_rad`（0.12 rad）停机；任一关节扭矩连续 3 个样本超过额定的 `max_torque_fraction`（0.7）停机；控制器数据帧 `servo.frame_stale_s`（0.05 s）不更新判定通信中断；PICO 停更超 `stale_timeout_s`（0.4 s）锁定，要松开 Grip 重新握持。
- **软限位只约束指令，不约束反馈**：指令必须在软限位内（`valid_command` 允许多 1°），反馈只要在控制器自己的限位内就有效（`valid_feedback`）。到限位时逆解失败会保持上一姿态。
- 回位路径防撞：`home_path_min_outward_m`（0.05）；`home_path_max_dip_m` 现为 null（用户说现场没有桌子，后来左臂下有桌子，但没让改），不要擅自改。
- 控制器的碰撞检测是关的（`CollEnable=0`），**必须有人守在物理急停旁**。
- 同一时间只能一个程序连控制器（UDP 4730）。
- `workspace_half_width_m: null`、无 ENABLE 确认、`auto_home` / `auto_home_left_arm: true` 都是用户明确要求的，不要擅自改回。
- 不要改控制器上的配置（`robot.ini`、`JointPIDCtlType`、`CollEnable`、系统升级、编码器清零）；不要用天机示例 `robot.ini` 的值当本机参数（J1–J7 额定扭矩本机是 108、108、35、35、18、18、18 N·m）。
- 两臂都装了手（1.15 kg），`config/marvin_speed.yaml` 的 `tool.A/B` 随使能写给控制器；**拆手或换工具必须改它**，否则控制器按 1.15 kg 补偿一个不存在的重量。
- **夹爪**（`marvin_arm/gripper.py`，SDK 原样在 `vendor/lzgripper/`，资料在 `~/lz_gripper`）：两只 LZ 两指夹爪挂在同一个 RS485 串口（`config/marvin_speed.yaml` 的 `gripper`：`port` 默认 `/dev/ttyUSB0`，**还没在现场确认**；地址 A=1、B=2）。串口由一个后台线程独占，主循环只传按键、读快照，所以夹爪的 RS485 往返不占 10 ms 控制周期。按键按下沿才算（启动时已按住的不算）。**夹爪出错只报告，不停手臂**（用户没要求它停手臂；需要的话再改）。退出时张开的夹爪 `free()`，闭合的保持夹持（免得夹着的东西掉下来）。闭合是限流夹持（`grip_current_a` 0.5 A，取自夹爪上位机的本机配置）。**遥操环境 `nero_vr` 里没有 pyserial**（2026-12-18 查过），实机前要 `pip install pyserial`，否则启动时报错、不使能。夹爪 SDK 的离线测试在 `nero_vr`（3.10）下全过；真夹爪没连过。
- 左臂 A 的 J7 在关节阻抗下曾经零输出，厂家说已修复（2026-11-05）；在阻抗下 J7 远离 0 时也出现过跟不住，用到左臂 J7 动作前先看原工程 CLAUDE.md 的相关条目。

## 命令

`python` 指 `env -u PYTHONPATH /home/robot/miniforge3/envs/nero_vr/bin/python`，在本目录下运行。

```bash
python -m unittest discover -s tests            # 测试（假 SDK、假控制器，不连真机）
bash scripts/run_marvin.sh --source pico --seconds 30   # 真实 PICO，离线预览
python -m marvin_arm.diagnose                   # 只读诊断（先关掉 MarvinPlatform）
python -m marvin_arm.load_ident plan --arm A    # 离线：负载辨识轨迹的起点和扫过的空间
```

## 现场参数

- 控制器 `192.168.1.190`，版本 100343024；SDK 100343014（`vendor/marvin_sdk_100343014`，原样副本，加载前校验 SHA-256）。电脑有线口 `enp0s31f6` 是 `192.168.1.18/24`（NetworkManager 连接 `NERO-Web`，要手动激活；掉了用 `nmcli connection up NERO-Web`）。
- 起始姿态：右臂 `[90, 90, -90, -90, 0, 0, 0]`，左臂 `[90, -90, -90, -90, 0, 0, 0]`（镜像规则：J1、J3、J5、J7 取反，J2、J4、J6 不变；左臂 home 不要换成真镜像，会把 J1 推到限位）。
- 方向矩阵：右 `[[0,0,-1],[0,1,0],[1,0,0]]`，左 `[[0,0,-1],[0,-1,0],[-1,0,0]]`（左臂没在真机上确认）。
- 控制：关节阻抗，刚度 `[10,10,10,8,6,6,4]` N·m/°，阻尼 `[0.3,0.3,0.3,0.2,0.2,0.2,0.2]`，100 Hz；速度第二档（平移 0.5 m/s、旋转 1.0 rad/s、关节 0.8 rad/s，控制器 40%）。
- 轨迹每帧含 `pico`、`controller` 和左臂 `left_arm`；出错停机的原因作为 `state: ERROR` 行写在轨迹最后一行。循环周期 10 ms 里放两条臂，周期拖长就把 `teleop.rate_hz` 降到 80 或 50。
- `pico_vr/`、`offline_preview/` 是从旧工程复制来的，改动要保持 NERO / AR5 / JAKA 行为不变。
