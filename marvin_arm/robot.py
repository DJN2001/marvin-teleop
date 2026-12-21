"""Checked Marvin adapter. Construct/connect is read-only until enable().

MarvinRobot keeps the SDK-independent safety checks of the ROKAE/JAKA drivers: identity, soft limits,
feedback freshness, the per-step joint speed budget, loop stalls, and a cleanup that tries every step.
All vendor calls go through MarvinBackend, over the vendored Tianji SDK (fx_robot.py / libMarvinSDK.so
100343014, UDP to the controller). Tests drive MarvinRobot with a fake backend and MarvinBackend with
a fake SDK module.

Unlike JAKA, enabling is a command here: set_state(3) puts the arm into joint impedance (the default) or, when the
operator picks it, set_state(1), position following (stiff: a load does not make the arm sag, and it does not give way
when it meets something; the torque it needs is the same; position mode was removed 2026-12-18 and is back
2026-12-19 as a switchable mode at the user's request). So the
program only does it after checks, from a verified hold at the measured joints, and leaves by holding
and setting state 0 (servo off, brakes on). Only the configured arm is ever commanded.
"""
import contextlib
import ctypes
import ipaddress
from numbers import Real
import signal
import time

import numpy as np

from .sdk import load_sdk

STATE_IDLE, STATE_POSITION, STATE_TORQUE, STATE_ERROR = 0, 1, 3, 100
IMPEDANCE_JOINT = 1
# What the program can enable: the controller state it asks for and how the operator hears about it.
SERVO_STATES = {'impedance': STATE_TORQUE, 'position': STATE_POSITION}
SERVO_TEXT = {'impedance': '阻抗', 'position': '位置模式'}


def enable_options(mode):
    """Keyword arguments for MarvinRobot.enable: none for impedance (the default), so impedance runs call it as before."""
    if mode not in SERVO_STATES:
        raise ValueError(f'mode must be one of {sorted(SERVO_STATES)}')
    return {} if mode == 'impedance' else {'mode': mode}
STATE_TEXT = {0: '下伺服', 1: '位置跟随', 2: 'PVT', 3: '扭矩/阻抗', 4: '协作释放', 100: '报错，需清错',
              101: '正在切换到位置', 102: '正在切换到PVT', 103: '正在切换到扭矩'}
# From the SDK README (ARM_ERR_*), shown with every arm error code.
ARM_ERRORS = {1: '总线拓扑异常（EtherCAT断开）', 2: '伺服故障', 3: 'PVT异常', 4: '请求进位置失败', 5: '进位置失败',
              6: '请求进扭矩失败（工具动力学参数、轴外力或内外编检查）', 7: '进扭矩失败', 8: '请求上伺服失败',
              9: '上伺服失败', 10: '请求下伺服失败', 11: '下伺服失败', 12: '内部错', 13: '急停',
              14: '配置了浮动基座但没有IMU', 15: 'PDO工作不正常', 16: '手臂为虚拟轴（启动时未检测到从站）'}
# Readback tolerances: the controller stores commands as float32.
DEG_TOLERANCE = 0.01
GAIN_TOLERANCE = 1e-3
TOOL_TOLERANCE = 1e-3
# A hold command may differ from the joints it was taken from only by sensor noise.
HOLD_MATCH_DEG = 0.5
POLL_S = 0.005
# send_cmd only queues a batch; the SDK's 1 kHz thread sends it, and until then clear_set refuses
# (m_SendTag pending). Two batches back to back (hold, then servo off) therefore need a short wait.
CLEAR_RETRY_S, CLEAR_TIMEOUT_S = 0.001, 0.02


def describe_state(state, error):
    text = f'状态 {state}（{STATE_TEXT.get(state, "未知")}）'
    if error:
        text += f'，臂错误码 {error}（{ARM_ERRORS.get(error, "SDK 说明中没有")}）'
    return text


class MarvinBackend:
    """Wrapper over the vendored fx_robot.Marvin_Robot for one arm ('A' left, 'B' right).

    Contract used by MarvinRobot (joint angles in radians, J1..J7):
      connect()                  open UDP and wait for data frames; no mode or parameter change
      identity()                 dict with 'type', 'dof', 'controller_version', 'state', 'error'
      controller_model()         DH rows, flange row and joint limits as stored on the controller
      read_joints()              measured joints of this arm
      start_servo(period, hold)  verified hold at `hold`, then joint impedance (state 3, type 1); with mode='position'
                                 position following (state 1) instead, without the impedance gains
      send_joints(q)             one absolute joint target
      motion_error()             None, or a string describing a controller problem
      stop_servo()               hold at the measured joints, then state 0; tries both steps
      disconnect()               release the SDK connection
    Raise on any SDK failure; MarvinRobot treats exceptions as faults.
    """

    def __init__(self, profile, sdk=None, clock=time.monotonic, sleep=time.sleep, arm=None):
        self.profile, self.servo = profile, profile['servo']
        self.arm = arm or profile['arm']
        if self.arm not in ('A', 'B') or profile['dof'] != 7:
            raise ValueError("config/marvin.json: arm must be 'A' or 'B' and dof 7")
        self.index = 'AB'.index(self.arm)
        self.tool = profile['tool'][self.arm]       # null = nothing mounted
        self.fx = sdk or load_sdk(profile)
        self.clock, self.sleep = clock, sleep
        self.robot = self.dcss = None
        self.shared = False  # True for a companion: it borrows another backend's connection and never closes it
        self.latest = None   # this arm's part of the last fresh subscription, for the trace
        self.connected = self.servo_requested = self.servo_active = False
        self.servo_state = STATE_TORQUE          # the state start_servo asked for (motion_error watches for it)
        self.servo_mode = 'impedance'
        self.last_serial = self.last_serial_change = None

    # --- low level -------------------------------------------------------------------------
    def _parameter(self, name, kind):
        # fx_robot.get_param('int') hands a 4-byte c_int to a C long*; read with the C types directly.
        value = ctypes.c_long(0) if kind == 'int' else ctypes.c_double(0)
        function = self.robot.robot.OnGetIntPara if kind == 'int' else self.robot.robot.OnGetFloatPara
        function.restype = ctypes.c_long
        result = function((ctypes.c_char*30)(*name.encode('ascii'), 0), ctypes.byref(value))
        if result < 0:
            raise RuntimeError(f'读取控制器参数 {name} 失败（返回 {result}）')
        return value.value

    def set_parameter(self, name, value):
        """Write one integer controller parameter (e.g. BRAK1 = 1 hold / 2 release). Raises on a negative return.

        Only for parameters that act as commands (brakes); never used for robot.ini settings, which
        change the controller and need the user's approval.
        """
        raw = name.encode('ascii')
        if len(raw) > 29:
            raise ValueError(f'参数名 {name} 太长')
        function = self.robot.robot.OnSetIntPara
        with contextlib.suppress(AttributeError):   # a ctypes function; test doubles are plain callables
            function.argtypes = [ctypes.c_char*30, ctypes.c_long]
            function.restype = ctypes.c_long
        result = function((ctypes.c_char*30)(*raw, 0), int(value))
        if result < 0:
            raise RuntimeError(f'设置控制器参数 {name} 失败（返回 {result}）')
        return result

    def _subscribe(self):
        data = self.robot.subscribe(self.dcss)
        if data is None:
            raise RuntimeError('Marvin SDK 订阅数据失败')
        return data

    def _fresh(self):
        """Subscribed data, refusing frames that stopped updating (the controller pushes about 1 kHz)."""
        data = self._subscribe()
        serial, now = data['outputs'][self.index]['frame_serial'], self.clock()
        if serial != self.last_serial:
            self.last_serial, self.last_serial_change = serial, now
        elif now-self.last_serial_change > self.servo['frame_stale_s']:
            raise RuntimeError(f'控制器数据帧 {now-self.last_serial_change:.3f} s 未更新，判定通信中断')
        self.latest = (data['states'][self.index], data['outputs'][self.index], data['inputs'][self.index])
        return data

    def _status(self, data):
        state = data['states'][self.index]
        return int(state['cur_state']), int(state['err_code'])

    def _check(self, ok, what):
        if ok is False or ok is None or ok == 0:
            raise RuntimeError(f'Marvin SDK {what} 失败')

    def _send(self, *settings):
        """One clear_set ... send_cmd batch; each setting is (method name, *args) on Marvin_Robot."""
        deadline = self.clock()+CLEAR_TIMEOUT_S
        while not self.robot.clear_set():
            if self.clock() > deadline:
                raise RuntimeError(f'Marvin SDK clear_set 失败：上一批指令 {CLEAR_TIMEOUT_S*1000:g} ms 内没有发出')
            self.sleep(CLEAR_RETRY_S)
        for name, *args in settings:
            self._check(getattr(self.robot, name)(self.arm, *args), name)
        self._check(self.robot.send_cmd(), 'send_cmd')

    def _wait(self, accepted, what):
        deadline = self.clock()+self.servo['state_change_timeout_s']
        while True:
            data = self._fresh()
            if accepted(data):
                return data
            state, error = self._status(data)
            if state == STATE_ERROR or error:
                raise RuntimeError(f'{what}失败：{describe_state(state, error)}')
            if self.clock() > deadline:
                raise RuntimeError(f'{what}超时（{self.servo["state_change_timeout_s"]:g} s）：{describe_state(state, error)}')
            self.sleep(POLL_S)

    # --- contract --------------------------------------------------------------------------
    def connect(self):
        ip = self.profile['connection'].get('robot_ip')
        if not isinstance(ip, str):
            raise ValueError('config/marvin.json 的 connection.robot_ip 尚未填写')
        address = ipaddress.IPv4Address(ip)
        if address.is_unspecified or address.is_multicast or address.is_loopback:
            raise ValueError('connection.robot_ip must be a unicast IPv4 address')
        self.robot, self.dcss = self.fx.Marvin_Robot(), self.fx.DCSS()
        if not self.robot.connect(str(address)):
            raise RuntimeError(f'无法连接 Marvin 控制器 {address}：本机 UDP 4730 端口可能被 MarvinPlatform 等程序占用')
        self.connected = True
        deadline, first = self.clock()+1.0, None
        while True:
            serial = self._subscribe()['outputs'][self.index]['frame_serial']
            first = serial if first is None else first
            if serial != first:
                self.last_serial, self.last_serial_change = serial, self.clock()
                return
            if self.clock() > deadline:
                raise RuntimeError(f'1 s 内收不到 {address} 的数据帧：检查网线、同网段 IP 和防火墙')
            self.sleep(POLL_S)

    def identity(self):
        state, error = self._status(self._fresh())
        prefix = f'R.A{self.index}.BASIC.'
        return {'type': self._parameter(prefix+'Type', 'int'), 'dof': self._parameter(prefix+'Dof', 'int'),
                'controller_version': self._parameter('VERSION', 'int'),
                'sdk_version': int(self.robot.SDK_version()), 'arm': self.arm, 'state': state, 'error': error}

    def controller_model(self):
        rows = [[self._parameter(f'R.A{self.index}.L{link}.DH.{key}', 'float') for key in ('Alpha', 'A', 'D', 'Theta')]
                for link in range(7)]
        flange = [self._parameter(f'R.A{self.index}.FLANGE.{key}', 'float') for key in ('Alpha', 'A', 'D', 'Theta')]
        limits = [[self._parameter(f'R.A{self.index}.L{link}.BASIC.{key}', 'float') for key in ('LimitNeg', 'LimitPos')]
                  for link in range(7)]
        return {'dh_alpha_a_d_theta': rows, 'flange_alpha_a_d_theta': flange, 'joint_limits_deg': limits}

    def read_joints(self):
        return np.deg2rad(self._fresh()['outputs'][self.index]['fb_joint_pos']).tolist()

    def sample(self):
        """What the controller reported in the last fresh frame, in degrees; None before the first one.

        received_cmd_deg is the command the controller has received (inputs.joint_cmd_pos): compared with
        the command the host sent it shows the host-to-controller delay. NOT out.fb_joint_cmd: in joint
        impedance that field equals the measured position (0.0001 deg apart in the 2026-11-04 run), so
        it only repeats the actual lag. frame_miss_cnt counts UDP command frames the controller missed;
        sensor torque shows contact and gravity load.
        """
        if self.latest is None:
            return None
        state, out, inp = self.latest
        rounded = lambda values: [round(float(value), 4) for value in values]
        counters = ('frame_miss_cnt', 'max_frame_miss_cnt', 'sys_cyc_miss_cnt', 'max_sys_cyc_miss_cnt', 'in_frame_serial')
        return {'frame_serial': int(out['frame_serial']), 'state': int(state['cur_state']), 'error': int(state['err_code']),
                'received_cmd_deg': rounded(inp['joint_cmd_pos']), 'joint_vel_deg_s': rounded(out['fb_joint_vel']),
                'sensor_torque_nm': rounded(out['fb_joint_sToq']),
                'encoder_deg': rounded(out['fb_joint_posE']) if 'fb_joint_posE' in out else None,   # the second position channel
                'motor_torque': rounded(out['fb_joint_cToq']) if 'fb_joint_cToq' in out else None,   # what the drive is producing
                'low_speed': out['low_speed_flag'] not in (b'\x00', 0, False, None),
                **{name: int(inp.get(name, 0)) for name in counters}}

    def torque_limits(self):
        """Rated torque (N*m) of J1..J7 as stored on the controller (R.A?.L?.BASIC.TorqueMax).

        The values in the SDK's example robot.ini are not this arm's: on 2026-11-05 arm B reported
        108, 108, 35, 35, 18, 18, 18 while the example lists 35 for J1 and J2.
        """
        return [self._parameter(f'R.A{self.index}.L{joint}.BASIC.TorqueMax', 'float') for joint in range(7)]

    def tool_dynamics(self):
        """The 10 numbers the controller takes for the tool on this arm: m (kg), centre of mass x y z (mm, flange frame), inertia x6 (omitted)."""
        if self.tool is None:
            return [0.0]*10
        return [float(self.tool['mass_kg']), *(float(value) for value in self.tool['com_mm']), *[0.0]*6]

    def servo_errors(self):
        return [self._parameter(f'SERVO{self.index}ERR{joint}', 'int') for joint in range(7)]

    def start_servo(self, period, hold, mode='impedance'):
        """Verified hold at `hold`, then the controller state of `mode`: joint impedance (3, type 1) or position following (1).

        Position mode is for a load the impedance gains would let sag (a dumbbell): the drives hold the commanded joints
        stiffly. It needs the same setup but for the impedance gains, and the torque the arm has to produce is the same
        (the torque guard in MarvinRobot.feedback applies to both)."""
        if mode not in SERVO_STATES:
            raise ValueError(f'mode must be one of {sorted(SERVO_STATES)}')
        target, name = SERVO_STATES[mode], SERVO_TEXT[mode]
        data = self._fresh()
        state, error = self._status(data)
        if state != STATE_IDLE or error:
            raise RuntimeError(f'{self.arm} 臂{describe_state(state, error)}，不进入{name}：'
                               '需要下伺服(0)且无错误；急停请先复位，报错请在 MarvinPlatform 清错后确认原因')
        servo = self.servo_errors()
        if any(servo):
            raise RuntimeError(f'{self.arm} 臂伺服错误码 {[hex(code) for code in servo]}，不进入{name}')
        hold_deg = np.rad2deg(np.asarray(hold, dtype=float))
        measured = np.asarray(data['outputs'][self.index]['fb_joint_pos'], dtype=float)
        if np.max(np.abs(measured-hold_deg)) > HOLD_MATCH_DEG:
            raise RuntimeError(f'保持指令与实测关节不一致，不进入{name}')
        stiffness, damping = self.servo['joint_stiffness_nm_per_deg'], self.servo['joint_damping']
        velocity, acceleration = self.servo['velocity_ratio_percent'], self.servo['acceleration_ratio_percent']
        # In state 0 these only fill the controller's input buffer. The joint command must equal the
        # measured joints before the state switch, or the arm would jump to whatever command was stored (0 at boot).
        tool = self.tool_dynamics()
        # The tool goes in the same batch, before the state switch: a controller without the tool's dynamics would
        # hold the arm against a weight it does not know about (and may refuse impedance, ARM_ERR_RequestSensorMode).
        # Its position offset (TCP) stays zero: the IK works on the flange.
        batch = [('set_vel_acc', velocity, acceleration)]
        if mode == 'impedance':
            batch.append(('set_joint_kd_params', list(stiffness), list(damping)))
        self._send(*batch, ('set_joint_cmd_pose', hold_deg.tolist()), ('set_tool', [0.0]*6, tool))

        def stored(data):
            inputs = data['inputs'][self.index]
            return (np.max(np.abs(np.asarray(inputs['joint_cmd_pos'])-hold_deg)) <= DEG_TOLERANCE
                    and inputs['joint_vel_ratio'] == velocity and inputs['joint_acc_ratio'] == acceleration
                    and (mode != 'impedance' or (np.max(np.abs(np.asarray(inputs['joint_k'])-stiffness)) <= GAIN_TOLERANCE
                                                 and np.max(np.abs(np.asarray(inputs['joint_d'])-damping)) <= GAIN_TOLERANCE))
                    and np.max(np.abs(np.asarray(inputs['tool_dyn'])-tool)) <= TOOL_TOLERANCE
                    and np.max(np.abs(np.asarray(inputs['tool_kine']))) <= TOOL_TOLERANCE)
        self._wait(stored, '写入保持指令、'+('阻抗参数和' if mode == 'impedance' else '')+'工具参数')
        # From here close() sets state 0 even if the switch fails half way.
        self.servo_requested = True
        self.servo_state, self.servo_mode = target, mode
        self._send(('set_state', target), *([('set_impedance_type', IMPEDANCE_JOINT)] if mode == 'impedance' else []))
        self._wait(lambda data: (self._status(data) == (target, 0)
                                 and (mode != 'impedance' or data['inputs'][self.index]['imp_type'] == IMPEDANCE_JOINT)),
                   '进入关节阻抗' if mode == 'impedance' else '进入位置模式')
        self.servo_active = True

    def send_joints(self, q):
        if not self.servo_active:
            raise RuntimeError(f'Marvin {"关节阻抗" if self.servo_mode == "impedance" else "位置模式"}尚未启动')
        values = [float(value) for value in np.rad2deg(np.asarray(q, dtype=float))]
        if len(values) != 7 or not all(np.isfinite(values)):
            raise ValueError('Marvin joint vector must contain seven finite angles')
        self._send(('set_joint_cmd_pose', values))

    def motion_error(self):
        state, error = self._status(self._fresh())
        if error or state == STATE_ERROR:
            return describe_state(state, error)
        if self.servo_active and state != self.servo_state:
            return f'{SERVO_TEXT[self.servo_mode]}过程中{describe_state(state, error)}'
        return None

    def stop_servo(self):
        """Hold at the measured joints, then state 0 (servo off, brakes on); the second runs even if the first raised."""
        errors = []
        try:
            if self.servo_requested:
                try:
                    measured = self._subscribe()['outputs'][self.index]['fb_joint_pos']
                    self._send(('set_joint_cmd_pose', [float(value) for value in measured]))
                except Exception as error:
                    errors.append(f'hold: {error}')
        finally:
            try:
                if self.servo_requested:
                    self._send(('set_state', STATE_IDLE))
                    self._wait(lambda data: self._status(data)[0] in (STATE_IDLE, STATE_ERROR), '下伺服')
            except Exception as error:
                errors.append(f'state 0: {error}')
            finally:
                self.servo_requested = self.servo_active = False
        if errors:
            raise RuntimeError('; '.join(errors))

    def companion(self, arm):
        """A backend for the other arm on this connection (the controller accepts one UDP client on port 4730).

        It shares the SDK object and subscription buffer, so both arms' commands go through the same
        Marvin_Robot; its disconnect() leaves the connection to the backend that opened it.
        """
        if not self.connected:
            raise RuntimeError('先连接控制器，再取另一条臂')
        other = MarvinBackend(self.profile, self.fx, self.clock, self.sleep, arm=arm)
        other.robot, other.dcss, other.connected, other.shared = self.robot, self.dcss, True, True
        return other

    def disconnect(self):
        if self.connected:
            self.connected = False
            if not self.shared:
                self.robot.release_robot()


def validate_identity(info, profile):
    expected = profile['connection']
    problems = []
    if expected.get('expected_robot_type') is not None and info.get('type') != expected['expected_robot_type']:
        problems.append(f"机型 {info.get('type')}，期望 {expected['expected_robot_type']}")
    if info.get('dof') != profile['dof']:
        problems.append(f"轴数 {info.get('dof')}，期望 {profile['dof']}")
    version = info.get('controller_version') or 0
    if version < profile['sdk']['min_controller_version']:
        problems.append(f'控制器版本 {version} 低于 SDK 要求的 {profile["sdk"]["min_controller_version"]}')
    if expected.get('expected_controller_version') is not None and version != expected['expected_controller_version']:
        problems.append(f'控制器版本 {version} 与记录的 {expected["expected_controller_version"]} 不同（升级后先确认 SDK 兼容）')
    if problems:
        raise RuntimeError(f'连接的不是配置中的 Marvin 机械臂：{"；".join(problems)}；{info}')


def compare_with_controller(model, controller):
    """Compare the DH table, flange row and joint limits in config/marvin.json with the controller's own.

    The model is built from these numbers, so they must agree to float32 precision; a calibration,
    a different arm or a changed configuration on the controller blocks enabling. Computation only.
    """
    profile = model.profile
    differences = {}
    for key in ('dh_alpha_a_d_theta', 'flange_alpha_a_d_theta', 'joint_limits_deg'):
        configured, actual = np.asarray(profile[key], dtype=float), np.asarray(controller[key], dtype=float)
        differences[key] = float(np.max(np.abs(configured-actual))) if configured.shape == actual.shape else float('inf')
    return {'passed': all(value <= 1e-3 for value in differences.values()), 'max_difference': differences}


class MarvinRobot:
    def __init__(self, model, backend=None, clock=time.monotonic):
        self.model, self.profile, self.clock = model, model.profile, clock
        self.backend = backend or MarvinBackend(self.profile)
        self.connected = self.enabled = self.touched_control = False
        self.last_feedback = self.last_send = self.last_q = self.feedback_q = None
        self.last_step_started_at = None
        self.commands_sent = 0
        self.mode = 'impedance'
        self.info = self.model_check = self.last_sample = None
        self.torque_limits, self.torque_strikes = None, 0
        # Set by close(): True when a state change had been requested, so a hold and servo off were sent.
        self.stopped_servo = False

    def connect(self):
        try:
            if not getattr(self.backend, 'connected', False):   # a companion backend arrives connected
                self.backend.connect()
            self.connected = True
            self.info = dict(self.backend.identity())
            validate_identity(self.info, self.profile)
            return self.read_joints()
        except BaseException:
            self.close()
            raise

    def read_joints(self):
        q = np.asarray(self.backend.read_joints(), dtype=float)
        if not self.model.valid_feedback(q):
            raise RuntimeError(f'Feedback is not {self.model.dof} finite joints within the controller joint limits: '
                               f'{np.round(np.rad2deg(q), 2).tolist()}')
        return q

    def enable(self, period=0.01, mode='impedance'):
        """Check, then switch the arm on in joint impedance (default) or, for a heavy load, in position following."""
        if not self.connected:
            raise RuntimeError('Connect and verify identity first')
        if mode not in SERVO_STATES:
            raise ValueError(f'mode must be one of {sorted(SERVO_STATES)}')
        if isinstance(period, bool) or not isinstance(period, Real) or not np.isfinite(period) or period <= 0:
            raise ValueError('Servo period must be finite and positive')
        if period > self.model.config['max_step_interval_s']:
            raise ValueError('Servo period exceeds the configured loop timeout')
        # IK runs on config/marvin.json; refuse to move if the controller holds different numbers.
        self.model_check = compare_with_controller(self.model, self.backend.controller_model())
        if not self.model_check['passed']:
            raise RuntimeError(f'config/marvin.json 与控制器 DH/限位不一致，拒绝使能：{self.model_check}；'
                               '请运行 python -m marvin_arm.diagnose 核对')
        limits = getattr(self.backend, 'torque_limits', None)
        if limits is not None and self.model.config.get('max_torque_fraction') is not None:
            self.torque_limits = np.asarray(limits(), dtype=float)
            if self.torque_limits.shape != (self.model.dof,) or not np.all(self.torque_limits > 0):
                raise RuntimeError(f'控制器返回的关节额定扭矩无效：{self.torque_limits.tolist()}，拒绝使能')
        q = self.read_joints()
        # Mark before the first change so partial setup is also cleaned up.
        self.touched_control = True
        if mode == 'impedance':
            self.backend.start_servo(period, q)
        else:
            self.backend.start_servo(period, q, mode=mode)
        self.mode = mode
        q = self.feedback()
        self.enabled, self.period = True, period
        self.last_step_started_at = None
        self.last_q, self.last_send = q.copy(), self.clock()
        self.send(q)
        return q

    def rearm(self):
        """Restart the send watchdog just before the control loop starts.

        With two arms the first one is enabled while the second is still being set up (parameter reads, hold
        read-back, state switch: more than max_step_interval_s on the real controller, 2026-11-05), so its
        watchdog expired before the loop ran. Only allowed while the enable hold is the one and only command
        sent: the arm is then in an impedance hold and has not moved, so nothing is being hidden.
        """
        if not self.enabled or self.commands_sent != 1:
            raise RuntimeError('The send watchdog can only be re-armed right after enabling')
        self.last_send, self.last_step_started_at = self.clock(), None

    def feedback(self):
        if not self.connected:
            raise RuntimeError('Robot is not connected')
        q = self.read_joints()
        self.feedback_q, self.last_feedback = q.copy(), self.clock()
        error = self.backend.motion_error()
        sample = getattr(self.backend, 'sample', None)
        self.last_sample = sample() if sample is not None else None
        if error:
            raise RuntimeError(f'Marvin controller reported a problem: {error}')
        self.check_torque()
        return q

    TORQUE_STRIKES = 3   # consecutive over-limit samples (30 ms at 100 Hz) before stopping: one spike is noise

    def check_torque(self):
        """Stop when a joint carries more than teleop.max_torque_fraction of its rated torque for a moment.

        Gravity and normal tracking stay far below (2026-11-04 run: at most 35 % of the rating), so this
        only fires on a large load, e.g. an arm pushing hard against something. It is a backstop, not
        the collision detection the controller has switched off (CollEnable=0): a gentle contact stays
        under it. Needs the ratings read in enable().
        """
        fraction = self.model.config.get('max_torque_fraction')
        if fraction is None or self.torque_limits is None or not self.last_sample:
            return
        torque = np.abs(np.asarray(self.last_sample['sensor_torque_nm'], dtype=float))
        over = torque > fraction*self.torque_limits
        self.torque_strikes = self.torque_strikes+1 if over.any() else 0
        if self.torque_strikes >= self.TORQUE_STRIKES:
            joint = int(np.argmax(torque/self.torque_limits))
            raise RuntimeError(f'J{joint+1} 扭矩 {torque[joint]:.1f} N·m 超过额定 {self.torque_limits[joint]:g} N·m 的 '
                               f'{fraction*100:.0f}%（连续 {self.TORQUE_STRIKES} 个样本），停止；检查手臂是否顶到东西')

    def send(self, q, limit_dt=None, step_started_at=None):
        """Check the host step's speed budget, then send one joint target.

        The driver supplies the same monotonic step start used by ArmSession.
        Comparing those starts avoids mistaking varying IK compute times for a
        false speed violation. Actual send gaps are still checked independently.
        This is a host command budget, not a guarantee of the controller's tracking.
        """
        if not self.enabled:
            raise RuntimeError('Motion output is disabled')
        q = np.asarray(q, dtype=float)
        now = self.clock()
        if not self.model.valid_command(q):
            raise ValueError(f'Command must contain exactly {self.model.dof} finite joints within soft limits')
        if not np.isfinite(now) or now < self.last_send or now < self.last_feedback:
            raise RuntimeError('Invalid monotonic clock for motion output')
        if now-self.last_feedback > self.model.config['feedback_timeout_s']:
            raise RuntimeError('Cannot send motion without recent feedback')
        elapsed = now-self.last_send
        if elapsed > self.model.config['max_step_interval_s']:
            raise RuntimeError('Command loop stalled')
        maximum_dt = self.model.config['max_limit_dt_s']
        budget = min(self.period, maximum_dt) if limit_dt is None else limit_dt
        if (isinstance(budget, bool) or not isinstance(budget, Real) or not np.isfinite(budget)
                or budget <= 0 or budget > maximum_dt+1e-9):
            raise ValueError('Invalid per-step speed budget')
        if step_started_at is None:
            observed_dt = max(self.period, elapsed) if self.commands_sent == 0 else elapsed
        else:
            if (isinstance(step_started_at, bool) or not isinstance(step_started_at, Real) or not np.isfinite(step_started_at)
                    or step_started_at > now+1e-9 or step_started_at < self.last_send-1e-9):
                raise ValueError('Invalid control step start time')
            observed_dt = (max(self.period, step_started_at-self.last_send)
                           if self.last_step_started_at is None
                           else step_started_at-self.last_step_started_at)
            if observed_dt <= 0 or observed_dt > self.model.config['max_step_interval_s']+1e-9:
                raise RuntimeError('Control step interval is invalid')
        if budget > observed_dt+1e-9:
            raise ValueError('Per-step speed budget exceeds the observed control interval')
        allowance = self.model.config['max_joint_speed_rad_s']*budget
        if np.max(np.abs(q-self.last_q)) > allowance+1e-8:
            raise ValueError('Joint command exceeds per-step speed limit')
        self.backend.send_joints(q.tolist())
        self.commands_sent += 1
        self.last_q, self.last_send = q.copy(), now
        if step_started_at is not None:
            self.last_step_started_at = step_started_at

    def close(self):
        """Hold, servo off and disconnect, trying every step. Returns step errors.

        A KeyboardInterrupt or SystemExit inside a step is held until every step has been tried and
        then re-raised, so it cannot leave the arm in impedance or the connection open. close_shielded()
        also keeps Ctrl+C and SIGTERM from arriving here at all.
        """
        errors, interrupted = [], None
        def attempt(label, function, *args):
            nonlocal interrupted
            try:
                function(*args)
            except Exception as error:
                errors.append(f'{label}: {error}')
            except BaseException as error:
                errors.append(f'{label}: interrupted ({type(error).__name__})')
                interrupted = interrupted or error
        self.enabled = False
        if self.connected:
            if self.touched_control:
                # A refused enable (wrong state, error, mismatch) never requested a state change: nothing to undo.
                self.stopped_servo = bool(getattr(self.backend, 'servo_requested', True))
                attempt('stop servo', self.backend.stop_servo)
            attempt('disconnect', self.backend.disconnect)
        self.connected = self.touched_control = False
        self.feedback_q = None
        if interrupted is not None:
            raise interrupted
        return errors


def exit_text(robot):
    """What close() actually did to the arm, for the operator."""
    if robot.stopped_servo:
        return f'机械臂已原地保持、下伺服（抱闸）并断开；累计发送 {robot.commands_sent} 条运动指令。'
    return (f'没有切换机械臂状态（未进入{"阻抗" if robot.mode == "impedance" else "位置模式"}），已断开；'
            f'累计发送 {robot.commands_sent} 条运动指令。')


SHIELDED_SIGNALS = (signal.SIGINT, signal.SIGTERM)


def close_shielded(robot):
    """robot.close() with Ctrl+C and SIGTERM held back until it returns.

    An operator who presses Ctrl+C a second time while the arm stops would otherwise interrupt
    the stop sequence. Blocked signals are not lost: they are delivered as soon as close() returns,
    so the caller still sees the KeyboardInterrupt, after the arm has left impedance.
    Falls back to a plain close() where signal masks are not available.
    """
    try:
        previous = signal.pthread_sigmask(signal.SIG_BLOCK, SHIELDED_SIGNALS)
    except (AttributeError, ValueError, OSError):
        return robot.close()
    try:
        return robot.close()
    finally:
        signal.pthread_sigmask(signal.SIG_SETMASK, previous)
