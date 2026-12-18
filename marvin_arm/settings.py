"""Validated, single-source settings for Marvin control; no device access."""
from copy import deepcopy
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SETTINGS_PATH = ROOT / 'config/marvin_speed.yaml'


def _keys(value, required, path):
    if not isinstance(value, dict):
        raise ValueError(f'{path} must be a mapping')
    missing, unknown = set(required)-value.keys(), value.keys()-set(required)
    if missing or unknown:
        raise ValueError(f'{path}: missing keys {sorted(missing)}, unknown keys {sorted(unknown)}')


def _number(value, path, minimum=0, maximum=None, *, positive=False, integer=False, nullable=False):
    if nullable and value is None:
        return
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
            or (integer and not isinstance(value, int)) or value < minimum
            or (positive and value == minimum) or (maximum is not None and value > maximum)):
        raise ValueError(f'{path}: invalid numeric value {value!r}')


def _boolean(value, path):
    if type(value) is not bool:
        raise ValueError(f'{path} must be true or false')


def _rotation(matrix, path):
    """A proper right-handed rotation written as three rows of three numbers."""
    if not isinstance(matrix, list) or len(matrix) != 3 or any(not isinstance(row, list) or len(row) != 3 for row in matrix):
        raise ValueError(f'{path} must be a 3x3 rotation matrix')
    for row in matrix:
        for value in row:
            _number(value, path, minimum=-math.inf)
    for i in range(3):
        for j in range(3):
            if abs(sum(matrix[k][i]*matrix[k][j] for k in range(3)) - (1 if i == j else 0)) > 1e-6:
                raise ValueError(f'{path} must be orthogonal')
    a, b, c = matrix
    determinant = a[0]*(b[1]*c[2]-b[2]*c[1])-a[1]*(b[0]*c[2]-b[2]*c[0])+a[2]*(b[0]*c[1]-b[1]*c[0])
    if abs(determinant-1) > 1e-6:
        raise ValueError(f'{path} must have determinant +1')


def validate_settings(settings):
    """Reject misspellings, stale switches and invalid values before opening any device."""
    _keys(settings, ('pico', 'teleop', 'robot_pose', 'servo', 'tool', 'gripper', 'ik_solver', 'output_step_check',
                     'runtime', 'grip_log', 'trace'), 'settings')
    pico = settings['pico']
    _keys(pico, ('side', 'position_filter_alpha', 'orientation_filter_alpha', 'headset_min_horizontal'), 'pico')
    if pico['side'] not in ('left', 'right'):
        raise ValueError('pico.side must be left or right')
    for key in ('position_filter_alpha', 'orientation_filter_alpha', 'headset_min_horizontal'):
        _number(pico[key], f'pico.{key}', maximum=1, positive=True)

    teleop = settings['teleop']
    positive = ('rate_hz', 'translation_scale', 'rotation_scale', 'stale_timeout_s',
                'max_step_interval_s', 'max_limit_dt_s', 'max_controller_jump_m',
                'max_controller_jump_rad', 'max_translation_speed_m_s', 'max_rotation_speed_rad_s',
                'max_joint_speed_rad_s', 'ik_position_tolerance_m', 'ik_rotation_tolerance_rad',
                'feedback_timeout_s', 'home_tolerance_deg', 'home_timeout_s',
                'model_position_tolerance_m', 'model_rotation_tolerance_rad')
    others = ('soft_margin_deg', 'grip_on', 'grip_off', 'workspace_half_width_m', 'max_tracking_error_rad',
              'home_settle_timeout_s', 'hold_on_ik_failure', 'posture_gain', 'elbow_guard', 'ik_compromise',
              'home_speed_ratio', 'home_max_joint_acceleration_rad_s2', 'home_minimum_duration_s',
              'reach_limit', 'stall_extrapolation_s', 'stall_extrapolation_min_gap_s',
              'home_offset_correction_max_deg', 'max_controller_speed_m_s', 'max_torque_fraction',
              'home_path_max_dip_m', 'home_path_min_outward_m')
    _keys(teleop, (*positive, *others), 'teleop')
    for key in positive:
        _number(teleop[key], f'teleop.{key}', positive=True)
    for key in ('soft_margin_deg', 'posture_gain', 'home_minimum_duration_s'):
        _number(teleop[key], f'teleop.{key}')
    for key in ('grip_on', 'grip_off'):
        _number(teleop[key], f'teleop.{key}', maximum=1)
    if teleop['grip_off'] >= teleop['grip_on']:
        raise ValueError('teleop.grip_off must be smaller than grip_on')
    for key in ('max_tracking_error_rad', 'home_settle_timeout_s', 'home_max_joint_acceleration_rad_s2'):
        _number(teleop[key], f'teleop.{key}', positive=True, nullable=True)
    _number(teleop['home_speed_ratio'], 'teleop.home_speed_ratio', maximum=1, positive=True)
    _number(teleop['stall_extrapolation_s'], 'teleop.stall_extrapolation_s', maximum=0.3, positive=True, nullable=True)
    _number(teleop['stall_extrapolation_min_gap_s'], 'teleop.stall_extrapolation_min_gap_s', maximum=0.1, nullable=True)
    tracking, correction = teleop['max_tracking_error_rad'], teleop['home_offset_correction_max_deg']
    if tracking is not None and correction is not None and correction > math.degrees(tracking)+1e-9:
        raise ValueError('teleop.home_offset_correction_max_deg must not exceed max_tracking_error_rad: a larger '
                         'home residual stops at the tracking-error check before it can be corrected')
    _number(teleop['home_offset_correction_max_deg'], 'teleop.home_offset_correction_max_deg', maximum=30,
            positive=True, nullable=True)
    _number(teleop['max_controller_speed_m_s'], 'teleop.max_controller_speed_m_s', minimum=1, positive=True, nullable=True)
    # Share of each joint's rated torque (read from the controller) above which the run stops; null = off.
    _number(teleop['max_torque_fraction'], 'teleop.max_torque_fraction', maximum=1, positive=True, nullable=True)
    # How far below both end points of the home path (base +Y is up) any link may dip; null = no check.
    _number(teleop['home_path_max_dip_m'], 'teleop.home_path_max_dip_m', maximum=1, nullable=True)
    # Closest any link origin may come to the arm's mounting plane (outward Z of its own base frame) on a home path.
    _number(teleop['home_path_min_outward_m'], 'teleop.home_path_min_outward_m', maximum=0.2, nullable=True)
    reach = teleop['reach_limit']
    if reach is not None:
        _keys(reach, ('start_ratio', 'max_ratio', 'slack_m', 'wall_smoothing'), 'teleop.reach_limit')
        for key in ('start_ratio', 'max_ratio'):
            _number(reach[key], f'teleop.reach_limit.{key}', maximum=1, positive=True)
        if reach['start_ratio'] >= reach['max_ratio']:
            raise ValueError('teleop.reach_limit.start_ratio must be smaller than max_ratio')
        _number(reach['slack_m'], 'teleop.reach_limit.slack_m', maximum=0.2, nullable=True)
        _number(reach['wall_smoothing'], 'teleop.reach_limit.wall_smoothing', maximum=0.95, nullable=True)
    elbow = teleop['elbow_guard']
    if elbow is not None:
        _keys(elbow, ('straight_margin_deg', 'elbow_down_gain'), 'teleop.elbow_guard')
        _number(elbow['straight_margin_deg'], 'teleop.elbow_guard.straight_margin_deg', maximum=30, nullable=True)
        _number(elbow['elbow_down_gain'], 'teleop.elbow_guard.elbow_down_gain', maximum=1)
    if 1 / teleop['rate_hz'] > teleop['max_step_interval_s']:
        raise ValueError('teleop.max_step_interval_s must cover one control period')
    if teleop['max_limit_dt_s'] > teleop['max_step_interval_s']:
        raise ValueError('teleop.max_limit_dt_s must not exceed max_step_interval_s')
    _boolean(teleop['hold_on_ik_failure'], 'teleop.hold_on_ik_failure')
    half = teleop['workspace_half_width_m']
    if half is not None:
        if not isinstance(half, list) or len(half) != 3:
            raise ValueError('teleop.workspace_half_width_m must be null or three positive numbers')
        for value in half:
            _number(value, 'teleop.workspace_half_width_m', positive=True)
    compromise = teleop['ik_compromise']
    if compromise is not None:
        _keys(compromise, ('enabled', 'rotation_weight', 'max_rotation_error_rad'), 'teleop.ik_compromise')
        _boolean(compromise['enabled'], 'teleop.ik_compromise.enabled')
        for key in ('rotation_weight', 'max_rotation_error_rad'):
            _number(compromise[key], f'teleop.ik_compromise.{key}', positive=True)

    pose = settings['robot_pose']
    _keys(pose, ('home_deg', 'left_home_deg', 'controller_to_robot', 'left_controller_to_robot'), 'robot_pose')
    home = pose['home_deg']
    # null until the Marvin home is decided; MarvinModel checks the count against the DH table.
    if home is not None:
        if not isinstance(home, list) or not home:
            raise ValueError('robot_pose.home_deg must be null or a list of joint angles')
        for angle in home:
            _number(angle, 'robot_pose.home_deg', minimum=-math.inf)
    _rotation(pose['controller_to_robot'], 'robot_pose.controller_to_robot')
    _rotation(pose['left_controller_to_robot'], 'robot_pose.left_controller_to_robot')

    servo = settings['servo']
    _keys(servo, ('joint_stiffness_nm_per_deg', 'joint_damping', 'velocity_ratio_percent',
                  'acceleration_ratio_percent', 'feedback_every_n_steps', 'frame_stale_s',
                  'state_change_timeout_s'), 'servo')
    # Joint impedance (state 3, type 1). Upper bounds from the Tianji MarvinPlatform guide for M6-CCS:
    # stiffness at most 10 N*m/deg per joint, damping 0..1.
    for key, maximum in (('joint_stiffness_nm_per_deg', 10), ('joint_damping', 1)):
        values = servo[key]
        if not isinstance(values, list) or len(values) != 7:
            raise ValueError(f'servo.{key} must list seven values')
        for value in values:
            _number(value, f'servo.{key}', maximum=maximum, positive=True)
    for key in ('velocity_ratio_percent', 'acceleration_ratio_percent'):
        _number(servo[key], f'servo.{key}', maximum=100, integer=True, positive=True)
    _number(servo['feedback_every_n_steps'], 'servo.feedback_every_n_steps', integer=True, positive=True)
    _number(servo['frame_stale_s'], 'servo.frame_stale_s', minimum=0.005, maximum=0.2)
    _number(servo['state_change_timeout_s'], 'servo.state_change_timeout_s', minimum=0.5, maximum=5)
    # Tianji: real-time points in position or impedance mode at no more than 200 Hz.
    _number(teleop['rate_hz'], 'teleop.rate_hz', minimum=20, maximum=200)
    if servo['feedback_every_n_steps']/teleop['rate_hz'] > teleop['feedback_timeout_s']/2:
        raise ValueError('servo.feedback_every_n_steps must read joints at least twice per teleop.feedback_timeout_s')
    # The controller caps joint speed at velocity_ratio_percent of 180 deg/s. It must not be slower
    # than the host's own limit, or the arm lags the commands until the tracking-error stop.
    if math.radians(180)*servo['velocity_ratio_percent']/100 < teleop['max_joint_speed_rad_s']*1.2:
        raise ValueError('servo.velocity_ratio_percent of 180 deg/s must be at least 1.2 x teleop.max_joint_speed_rad_s')

    # What is mounted on each arm's flange, sent to the controller with the impedance parameters. Millimetres for the centre of
    # mass (checked on the controller 2026-11-05: its external-torque estimate cancels with mm, a value in metres is read as ~0.1 mm).
    tool = settings['tool']
    _keys(tool, ('A', 'B'), 'tool')
    for arm, spec in tool.items():
        if spec is None:
            continue
        _keys(spec, ('mass_kg', 'com_mm'), f'tool.{arm}')
        _number(spec['mass_kg'], f'tool.{arm}.mass_kg', maximum=6, positive=True)       # the M6S payload is 6 kg
        com = spec['com_mm']
        if not isinstance(com, list) or len(com) != 3:
            raise ValueError(f'tool.{arm}.com_mm must list x, y, z in millimetres')
        for value in com:
            _number(value, f'tool.{arm}.com_mm', minimum=-500, maximum=500)
        if math.sqrt(sum(value*value for value in com)) > 500:
            raise ValueError(f'tool.{arm}.com_mm is more than 500 mm from the flange (metres written as millimetres, or the other way round?)')
    # LZ two-finger grippers on one RS485 port (marvin_arm/gripper.py).
    gripper = settings['gripper']
    _keys(gripper, ('enabled', 'port', 'baudrate', 'address', 'travel_deg', 'speed_rpm', 'move_current_a',
                    'grip_current_a', 'home_current_a', 'home_rpm', 'acc_rpm_s', 'per_arm'), 'gripper')
    _boolean(gripper['enabled'], 'gripper.enabled')
    if not isinstance(gripper['port'], str) or not gripper['port']:
        raise ValueError('gripper.port must be a serial device path such as /dev/ttyUSB0')
    _number(gripper['baudrate'], 'gripper.baudrate', integer=True, positive=True)
    _keys(gripper['address'], ('A', 'B'), 'gripper.address')
    for arm, address in gripper['address'].items():
        _number(address, f'gripper.address.{arm}', minimum=1, maximum=254, integer=True)
    if gripper['address']['A'] == gripper['address']['B']:
        raise ValueError('gripper.address: the two grippers share one bus and need different addresses')
    _number(gripper['travel_deg'], 'gripper.travel_deg', maximum=360, positive=True)
    _number(gripper['speed_rpm'], 'gripper.speed_rpm', maximum=1000, positive=True)
    _number(gripper['home_rpm'], 'gripper.home_rpm', maximum=200, positive=True)
    _number(gripper['acc_rpm_s'], 'gripper.acc_rpm_s', maximum=20000, positive=True, nullable=True)
    for key in ('move_current_a', 'grip_current_a', 'home_current_a'):
        _number(gripper[key], f'gripper.{key}', maximum=3, positive=True)
    # The two grippers carry different fixtures: any of the per-gripper values may be overridden for one arm.
    _keys(gripper['per_arm'], ('A', 'B'), 'gripper.per_arm')
    limits = {'travel_deg': (360, 0), 'speed_rpm': (1000, 0), 'home_rpm': (200, 0), 'acc_rpm_s': (20000, 0),
              'move_current_a': (3, 0), 'grip_current_a': (3, 0), 'home_current_a': (3, 0)}
    for arm, override in gripper['per_arm'].items():
        if override is None:
            continue
        if not isinstance(override, dict) or set(override)-set(limits):
            raise ValueError(f'gripper.per_arm.{arm} must be null or a mapping of {sorted(limits)}')
        for key, value in override.items():
            _number(value, f'gripper.per_arm.{arm}.{key}', maximum=limits[key][0], positive=True)
    solver = settings['ik_solver']
    _keys(solver, ('max_nfev', 'exact_rotation_weight', 'seed_regularization_weight',
                   'ftol', 'xtol', 'gtol', 'posture_pinv_rcond'), 'ik_solver')
    _number(solver['max_nfev'], 'ik_solver.max_nfev', integer=True, positive=True)
    for key in ('exact_rotation_weight', 'seed_regularization_weight'):
        _number(solver[key], f'ik_solver.{key}')
    if (compromise is not None and compromise['enabled']
            and compromise['rotation_weight'] >= solver['exact_rotation_weight']):
        raise ValueError('teleop.ik_compromise.rotation_weight must be smaller than '
                         'ik_solver.exact_rotation_weight when enabled (position-priority fallback)')
    for key in ('ftol', 'xtol', 'gtol'):
        _number(solver[key], f'ik_solver.{key}', minimum=2.220446049250313e-16, positive=True)
    _number(solver['posture_pinv_rcond'], 'ik_solver.posture_pinv_rcond', maximum=1)
    output = settings['output_step_check']
    _keys(output, ('max_attempts', 'shrink_factor'), 'output_step_check')
    _number(output['max_attempts'], 'output_step_check.max_attempts', integer=True, positive=True)
    _number(output['shrink_factor'], 'output_step_check.shrink_factor', positive=True)
    if output['shrink_factor'] >= 1:
        raise ValueError('output_step_check.shrink_factor must be less than 1')
    runtime = settings['runtime']
    _keys(runtime, ('default_run_seconds', 'status_print_interval_s', 'auto_home', 'auto_home_left_arm',
                    'teleop_left_arm'), 'runtime')
    # null runs until Ctrl+C.
    _number(runtime['default_run_seconds'], 'runtime.default_run_seconds', positive=True, nullable=True)
    _number(runtime['status_print_interval_s'], 'runtime.status_print_interval_s', positive=True)
    _boolean(runtime['auto_home'], 'runtime.auto_home')
    _boolean(runtime['auto_home_left_arm'], 'runtime.auto_home_left_arm')
    _boolean(runtime['teleop_left_arm'], 'runtime.teleop_left_arm')
    left = pose['left_home_deg']
    if runtime['auto_home_left_arm'] and (not isinstance(left, list) or len(left) != 7):
        raise ValueError('robot_pose.left_home_deg must list seven angles when runtime.auto_home_left_arm is true')
    for angle in left or []:
        _number(angle, 'robot_pose.left_home_deg', minimum=-math.inf)
    log = settings['grip_log']
    _keys(log, ('enabled', 'window_s', 'directory', 'queue_items'), 'grip_log')
    _boolean(log['enabled'], 'grip_log.enabled')
    _number(log['window_s'], 'grip_log.window_s', positive=True)
    _number(log['queue_items'], 'grip_log.queue_items', integer=True, positive=True)
    if not isinstance(log['directory'], str) or not log['directory'].strip():
        raise ValueError('grip_log.directory must be a nonempty path')
    trace = settings['trace']
    _keys(trace, ('enabled', 'every_n_steps', 'queue_items'), 'trace')
    _boolean(trace['enabled'], 'trace.enabled')
    _number(trace['every_n_steps'], 'trace.every_n_steps', integer=True, positive=True)
    _number(trace['queue_items'], 'trace.queue_items', integer=True, positive=True)
    return settings


def load_settings(path=None):
    try:
        import yaml
    except ImportError:
        try:
            # The project includes the documented pure-Python PyYAML dependency.
            from vendor.python import yaml
        except ImportError as error:
            raise RuntimeError('缺少 PyYAML 和工程内置依赖，无法读取 config/marvin_speed.yaml。请使用本工程 Python 安装 requirements.txt；不会忽略 YAML 或退回旧参数。') from error

    class UniqueSafeLoader(yaml.SafeLoader):
        pass

    def unique_mapping(loader, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            key = loader.construct_object(key_node, deep=deep)
            if not isinstance(key, str) or key in result:
                raise ValueError(f'YAML 配置键必须是唯一字符串：{key!r}')
            result[key] = loader.construct_object(value_node, deep=deep)
        return result

    UniqueSafeLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)
    source = Path(path) if path is not None else SETTINGS_PATH
    try:
        parsed = yaml.load(source.read_text(encoding='utf-8'), Loader=UniqueSafeLoader)
    except yaml.YAMLError as error:
        raise ValueError(f'无法解析控制配置 {source}: {error}') from error
    return validate_settings(parsed)


def merge_profile(profile, settings):
    """Hardware identity/model stay in JSON; the complete control sections come from YAML."""
    result = deepcopy(profile)
    settings = deepcopy(validate_settings(settings))
    for key in ('teleop', 'pico', 'servo', 'tool', 'gripper', 'ik_solver', 'output_step_check', 'runtime', 'grip_log', 'trace'):
        result[key] = settings[key]
    result.update(settings['robot_pose'])
    return result


def load_pico_settings(profile=None):
    if profile is None:
        # Local import avoids sdk -> settings -> sdk during module import.
        from .sdk import load_profile
        profile = load_profile()
    base = json.loads((ROOT / 'config/pico.json').read_text(encoding='utf-8'))
    allowed = {'side', 'position_filter_alpha', 'orientation_filter_alpha', 'headset_min_horizontal',
               'rate_hz', 'stale_timeout_s', 'motion_log', 'note'}
    if set(base)-allowed:
        raise ValueError(f'config/pico.json contains legacy motion overrides {sorted(set(base)-allowed)}; use config/marvin_speed.yaml')
    # The old motion logger is only used by the copied reference-preview entrypoint.
    base.pop('motion_log', None)
    return {**base, **profile['pico'], 'rate_hz': profile['teleop']['rate_hz'],
            'stale_timeout_s': profile['teleop']['stale_timeout_s']}
