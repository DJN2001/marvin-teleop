"""The teleop-related scripts the GUI offers (all through scripts/*.sh, the same as from a terminal).

moves=True: the script enables the arms or sends commands to the controller (red in the window; hand on the E-stop).
Brake release is here since 2026-12-19 (user request) behind a yes/no confirmation; load identification is not (terminal only).
'{state}' in an argument list is replaced by --publish-state <address> so the recorder receives the teleop state.
'{mode}' is replaced by --servo-mode position when the window's 模式 is 位置 (nothing for 阻抗, the script's default).
group: where the window shows it — 'teleop' / 'variant' (start buttons), 'brake', 'connection', 'tools' (the 更多 menu).
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Action:
    label: str
    script: str
    args: tuple = ()
    moves: bool = False
    tip: str = ''
    group: str = 'tools'
    confirm: str = ''              # a yes/no question asked before running (empty: run at once)


RELEASE_WARNING = ('强制松闸后，{arm}会失去全部保持力，在重力下掉落。\n\n'
                   '请确认：已经用手扶住{arm}，并且急停在手边。\n点「是」后先倒计时 5 s，之后抱闸才会松开。')

ACTIONS = (
    Action('开始遥操', 'run_marvin.sh', ('--source', 'pico', '--enable-motion', '{mode}', '{state}'), True,
           '夹爪先回零，然后两臂按所选模式（阻抗 / 位置）使能并自动回起始姿态。\nGrip 按住跟随；右 B / 左 Y 回起始姿态；右 A 开合右夹爪、左 X 开合左夹爪。', 'teleop'),
    Action('开始遥操（不连夹爪）', 'run_marvin.sh', ('--source', 'pico', '--enable-motion', '--no-gripper', '{mode}', '{state}'), True,
           '同上，不连夹爪（数据里夹爪记为张开 0）。', 'variant'),
    Action('松闸 左臂 A', 'brake.sh', ('release', '--arm', 'A'), True, '强制松开左臂抱闸，可以用手摆动手臂。', 'brake',
           RELEASE_WARNING.format(arm='左臂 A')),
    Action('松闸 右臂 B', 'brake.sh', ('release', '--arm', 'B'), True, '强制松开右臂抱闸，可以用手摆动手臂。', 'brake',
           RELEASE_WARNING.format(arm='右臂 B')),
    Action('抱闸 左臂 A', 'brake.sh', ('hold', '--arm', 'A'), False, '立刻强制抱闸左臂。', 'brake'),
    Action('抱闸 右臂 B', 'brake.sh', ('hold', '--arm', 'B'), False, '立刻强制抱闸右臂。', 'brake'),
    Action('读取控制器状态', 'diagnose.sh', tip='只读控制器状态（UDP 4730 要空闲）', group='connection'),
    Action('PICO 离线预览', 'run_marvin.sh', ('--source', 'pico', '{state}'),
           tip='真实 PICO，只在模型里跟随，不连控制器。可以用来试录制流程：state 用的是指令值。'),
    Action('右臂 B 回起始姿态', 'go_home.sh', ('{mode}',), True, '右臂回起始姿态 [90, 90, -90, -90, 0, 0, 0]'),
    Action('左臂 A 回起始姿态', 'go_home.sh', ('--arm', 'A', '{mode}'), True, '左臂回起始姿态 [90, -90, -90, -90, 0, 0, 0]'),
    Action('安全下伺服（两臂）', 'servo_off.sh', ('--arm', 'both'), True,
           '两臂各自：已经是状态 0 的不发指令；否则原地保持后切状态 0（抱闸）。先左后右。'),
    Action('PICO USB 隧道', 'pico_adb.sh', tip='adb reverse，头显经 USB 连 PC 服务'),
    Action('PICO USB 状态', 'pico_adb.sh', ('status',)),
)

MOVING = tuple(a for a in ACTIONS if a.moves)
SAFE = tuple(a for a in ACTIONS if not a.moves)


def group(name):
    return tuple(a for a in ACTIONS if a.group == name)


def find(label):
    return next(a for a in ACTIONS if a.label == label)


def command(action, state_address, mode='impedance'):
    args = []
    for arg in action.args:
        if arg == '{state}':
            args += ['--publish-state', state_address]
        elif arg == '{mode}':
            args += ['--servo-mode', mode] if mode != 'impedance' else []
        else:
            args.append(arg)
    return ['bash', f'scripts/{action.script}', *args]
