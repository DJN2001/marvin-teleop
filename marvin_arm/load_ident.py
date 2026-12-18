"""Tool-load identification of either arm (right arm B by default, --arm A for the left) with Tianji's own excitation
trajectory (PVT): LoadIdenTraj_MarvinCCS_Right.fmv for B, ..._Left.fmv for A, both unchanged from the SDK.

  python -m marvin_arm.load_ident plan [--tool-length-m 0.24]      # offline: what the trajectory does to this arm
  python -m marvin_arm.load_ident collect --label load             # MOVES THE ARM: ~20 s of fast PVT motion, tool mounted
  python -m marvin_arm.load_ident collect --label noload           # the same run with the tool taken off
  python -m marvin_arm.load_ident identify                         # offline: the 10 tool dynamics parameters
  (every action takes --arm A|B; default B. Runs are kept apart per arm.)

The controller side of the SDK works out the tool's mass, centre of mass and inertia from the difference between two runs of
the same trajectory, one with the tool and one without (SDK demo showcase_identy_tool_dynamic_CCS_B.py), so both runs are
needed. The arm must already stand at the first point of the trajectory (joint_move --to, printed by `plan`) in servo off.

THE ARM MOVES FAST (peaks 100-150 deg/s, up to 800 deg/s^2 on the wrist) over a large part of its reach, in PVT mode, which
is position control without impedance. The E-stop must be closed and at hand and the space around the arm free (`plan` prints
it). While it runs the program stops the arm (stop_running, then servo off) if the arm leaves the planned path, any joint
moves faster than planned, a joint torque goes above a fraction of its rating, or the controller reports a state change or
an error. --speed below 1 plays a slower copy to look at the clearance first; such runs are not used for the identification.
Only one program may talk to the controller (UDP 4730).
"""
import argparse
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import re
import shutil
import signal
import sys
import time
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline

from .brake import shielded
from .companion import companion_profile
from .model import MarvinModel
from .robot import (CLEAR_RETRY_S, CLEAR_TIMEOUT_S, STATE_ERROR, STATE_IDLE, TOOL_TOLERANCE, MarvinBackend, describe_state,
                    validate_identity)
from .sdk import ROOT, load_profile, load_sdk, sdk_paths

STATE_PVT = 2
PVT_ID = 3
COLUMNS = 'XYZABCUVW'                 # J1..J7, an always-zero eighth joint, and the tag column
# The SDK README plans PVT files at 500 Hz; at that rate the peaks of the Tianji file (150 deg/s, 800 deg/s^2) sit just under
# the arm's VelMax 180 deg/s and AccMax 900 deg/s^2 of the robot.ini. The speed guard below would stop a faster playback.
POINT_RATE_HZ = 500.0
TRAJECTORY = Path('CommonConfig/LoadData_ccs/LoadData/IdenTraj/LoadIdenTraj_MarvinCCS_Right.fmv')
TRAJECTORIES = {'B': TRAJECTORY, 'A': TRAJECTORY.with_name('LoadIdenTraj_MarvinCCS_Left.fmv')}
ARM_NAMES = {'A': '左臂 A', 'B': '右臂 B'}
LOAD_DATA_DIR = Path('CommonConfig/LoadData_ccs/LoadData')
RUNS_DIR = ROOT/'artifacts/marvin/load_ident'
GATHER_COLUMNS, GATHER_ROWS = 15, 1_000_000      # 7 positions, 7 sensor torques, the tag column (as in the SDK demo)
MIN_ROWS = 1000

START_TOLERANCE_DEG = 1.5             # how far the arm may be from the first point before the run is refused (a 1.18 kg hand sags J4 by 0.9 deg in impedance)
TRACK_LIMIT_DEG = 6.0                 # farthest the arm may be from the planned path (searched +-TRACK_WINDOW_S in time)
TRACK_WINDOW_S = 1.0
TORQUE_FRACTION, TORQUE_SAMPLES = 0.8, 3
VELOCITY_MARGIN, VELOCITY_SLACK_DEG_S = 1.3, 5.0
# The run counts as started once a joint has moved this far from where the arm stood: pvt_run_state is not used for that,
# since a 'running' report during loading would shift the time base of the tracking check.
MOTION_DEG = 0.3
START_TIMEOUT_S = 10.0                # the arm must have started moving by then
# The run is over once the planned time has passed and the arm stands still at the last point (pvt_run_state may not update).
END_MARGIN_S, OVERRUN_S, END_TOLERANCE_DEG, STILL_DEG_S = 1.0, 15.0, 2.0, 1.0
POLL_S = 0.01
SAVE_TIMEOUT_S = 30.0


# --- the trajectory file ------------------------------------------------------------------------------
def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def load_trajectory(path):
    """(joints in degrees (n, 7), tag column (n,)) from a Tianji PVT file: 'PoinType=9@n', then one 'X a$Y b$...$W t$' row per point."""
    lines = Path(path).read_text(encoding='ascii').splitlines()
    header = re.fullmatch(r'PoinType=9@(\d+)', lines[0].strip()) if lines else None
    if header is None:
        raise ValueError(f'{path}: first line is not "PoinType=9@<points>"')
    rows = [dict(re.findall(r'([XYZABCUVW]) (-?[\d.]+)', line)) for line in lines[1:] if line.strip()]
    if len(rows) != int(header.group(1)) or any(set(row) != set(COLUMNS) for row in rows):
        raise ValueError(f'{path}: {len(rows)} rows, header says {header.group(1)}, or a row lacks one of {COLUMNS}')
    values = np.array([[float(row[key]) for key in COLUMNS] for row in rows])
    if np.any(values[:, 7] != 0):
        raise ValueError(f'{path}: the eighth joint column is not zero')
    return values[:, :7], values[:, 8]


def write_trajectory(path, joints_deg, tags):
    lines = [f'PoinType=9@{len(joints_deg)}']
    for q, tag in zip(joints_deg, tags):
        lines.append('$'.join(f'{key} {value:.6f}' for key, value in zip(COLUMNS, [*q, 0.0, tag]))+'$')
    Path(path).write_text('\n'.join(lines)+'\n', encoding='ascii', newline='\n')     # LF only: the controller rejects CRLF


def slowed(joints_deg, tags, speed):
    """The same path played at `speed` (0.1..1) of the original rate: a cubic spline through the points, tags by nearest point."""
    if speed == 1.0:
        return np.asarray(joints_deg, dtype=float), np.asarray(tags, dtype=float)
    joints, tags = np.asarray(joints_deg, dtype=float), np.asarray(tags, dtype=float)
    count = len(joints)
    original = np.arange(count)/POINT_RATE_HZ
    new_count = int(round((count-1)/speed))+1
    at = np.minimum(np.arange(new_count)/POINT_RATE_HZ*speed, original[-1])
    nearest = np.minimum(np.rint(at*POINT_RATE_HZ).astype(int), count-1)
    return CubicSpline(original, joints, axis=0)(at), tags[nearest]


def envelope(model, joints_deg, tool_length_m=0.0, stride=5):
    """What the trajectory does to this arm: duration, peak joint speeds/accelerations, the soft-limit check and the space it sweeps
    (link origins and the tool tip, metres in the arm's base frame: X forward, Y up, Z outward). Every `stride`-th point is sampled."""
    joints = np.asarray(joints_deg, dtype=float)
    velocity = np.abs(np.diff(joints, axis=0)).max(axis=0)*POINT_RATE_HZ
    acceleration = np.abs(np.diff(joints, n=2, axis=0)).max(axis=0)*POINT_RATE_HZ**2
    tips, lowest, closest = [], [], []
    for sample in np.deg2rad(joints[::stride]):
        transforms = model.chain(sample)
        tip = (transforms[-1] @ np.array([0.0, 0.0, tool_length_m, 1.0]))[:3]
        origins = np.array([t[:3, 3] for t in transforms[1:]]+[tip])
        tips.append(tip)
        lowest.append((model.up_sign*origins[:, 1]).min())      # height along the arm's own up (the left base has Y down)
        closest.append(origins[:, 2].min())
    tips = np.array(tips)
    return {'points': len(joints), 'duration_s': len(joints)/POINT_RATE_HZ,
            'inside_soft_limits': bool(all(model.valid_command(np.deg2rad(q)) for q in joints[::stride])),
            'peak_speed_deg_s': velocity.tolist(), 'peak_accel_deg_s2': acceleration.tolist(),
            'tip_min_m': tips.min(axis=0).tolist(), 'tip_max_m': tips.max(axis=0).tolist(),
            'lowest_height_m': float(min(lowest)), 'closest_to_mounting_plane_m': float(min(closest))}


def describe_envelope(info, tool_length_m):
    names = ('X 前', 'Y', 'Z')
    tip = '；'.join(f'{name} [{low:.2f}, {high:.2f}]' for name, low, high in zip(names, info['tip_min_m'], info['tip_max_m']))
    return (f'轨迹 {info["points"]} 点，约 {info["duration_s"]:.1f} s（按 {POINT_RATE_HZ:g} Hz）；软限位内：{"是" if info["inside_soft_limits"] else "否"}\n'
            f'  各关节峰值速度 {np.round(info["peak_speed_deg_s"], 0).tolist()} °/s；峰值加速度 {np.round(info["peak_accel_deg_s2"], 0).tolist()} °/s²\n'
            f'  手尖（法兰前 {tool_length_m*100:g} cm）扫过的空间(m，该臂基座系；右臂 Y 上、Z 向右外侧，左臂基座绕 X 转 180°：Y 下、Z 向左外侧)：{tip}\n'
            f'  任一连杆/手尖最低到肩部下方 {-info["lowest_height_m"]:.2f} m；离安装面最近 {info["closest_to_mounting_plane_m"]:.2f} m')


# --- talking to the controller ------------------------------------------------------------------------
def collect_ids(arm, sdk_version):
    """The 35 data-collection ids of the SDK demo: 7 joint positions, 7 sensor torques, the PVT tag column, zero padded."""
    offset = 100 if arm == 'B' else 0
    tag = 66 if sdk_version > 100343007 else 76
    ids = [offset+joint for joint in range(7)]+[offset+50+joint for joint in range(7)]+[offset+tag]
    return ids+[0]*(35-len(ids))


def raw_batch(backend, call):
    """One clear_set / call / send_cmd batch for SDK functions that take no arm argument (MarvinBackend._send passes one)."""
    deadline = backend.clock()+CLEAR_TIMEOUT_S
    while not backend.robot.clear_set():
        if backend.clock() > deadline:
            raise RuntimeError(f'Marvin SDK clear_set 失败：上一批指令 {CLEAR_TIMEOUT_S*1000:g} ms 内没有发出')
        backend.sleep(CLEAR_RETRY_S)
    call(backend.robot)
    backend._check(backend.robot.send_cmd(), 'send_cmd')


def shut_down(backend, gathering, emit):
    """Stop the motion, servo off (brakes on), stop collecting. Every step is tried; returns the list of problems."""
    problems = []

    def servo_off():
        backend._send(('set_state', STATE_IDLE))
        backend._wait(lambda data: backend._status(data)[0] in (STATE_IDLE, STATE_ERROR), '下伺服')
    steps = [('停止运动', lambda: backend.robot.stop_running(backend.arm)), ('下伺服', servo_off)]
    if gathering:
        steps.append(('停止采集', lambda: raw_batch(backend, lambda robot: robot.stop_collect_data())))
    for what, step in steps:
        try:
            step()
        except Exception as error:
            problems.append(f'{what}: {error}')
            emit(f'  {what}失败：{error}')
    return problems


def wait_for_file(path, clock, sleep, timeout_s=SAVE_TIMEOUT_S):
    """Wait until the saved data file exists and has stopped growing."""
    deadline, last, stable_since = clock()+timeout_s, -1, None
    while clock() < deadline:
        size = path.stat().st_size if path.exists() else -1
        if size > 0 and size == last:
            if clock()-stable_since >= 0.3:
                return
        else:
            stable_since = clock()
        last = size
        sleep(0.1)
    raise RuntimeError(f'{timeout_s:g} s 内没有拿到采集数据文件 {path}')


def raw_to_csv(raw_path, csv_path):
    """The SDK demo's post-processing: skip the header, split rows on '$', keep each field's value, drop the first two fields."""
    rows = []
    for line in Path(raw_path).read_text().splitlines()[1:]:
        numbers = [part.split()[-1] for part in line.strip().split('$') if part]
        rows.append(numbers[2:] if len(numbers) >= 2 else numbers)
    widths = sorted({len(row) for row in rows})
    if len(rows) < MIN_ROWS or widths != [GATHER_COLUMNS]:
        raise RuntimeError(f'采集数据格式不对：{len(rows)} 行，每行的列数 {widths}（要求至少 {MIN_ROWS} 行、每行 {GATHER_COLUMNS} 列）；'
                           f'原始文件保留在 {raw_path}')
    Path(csv_path).write_text('\n'.join(','.join(row) for row in rows)+'\n', encoding='ascii')
    return len(rows)


class Guards:
    """Per-sample checks while the trajectory runs; check() raises RuntimeError to stop the arm."""

    def __init__(self, joints_deg, rated_nm, peak_speed_deg_s, origin_deg=None):
        self.joints, self.rated = np.asarray(joints_deg, dtype=float), np.asarray(rated_nm, dtype=float)
        self.origin = self.joints[0] if origin_deg is None else np.asarray(origin_deg, dtype=float)
        self.allowed_speed = VELOCITY_MARGIN*np.asarray(peak_speed_deg_s, dtype=float)+VELOCITY_SLACK_DEG_S
        self.run_started_at = None
        self.over_torque = 0
        self.peak_track_deg, self.peak_torque_fraction = 0.0, 0.0
        self.peak_speed = np.zeros(7)

    def check(self, now, q_deg, velocity_deg_s, torque_nm, run_state):
        q, velocity, torque = (np.asarray(x, dtype=float) for x in (q_deg, velocity_deg_s, torque_nm))
        if run_state == 3:
            raise RuntimeError('控制器报告 PVT 运行出错（pvt_run_state=3）')
        if self.run_started_at is None and np.max(np.abs(q-self.origin)) > MOTION_DEG:
            self.run_started_at = now
        self.peak_speed = np.maximum(self.peak_speed, np.abs(velocity))
        fast = np.flatnonzero(np.abs(velocity) > self.allowed_speed)
        if fast.size:
            j = int(fast[0])
            raise RuntimeError(f'J{j+1} 速度 {abs(velocity[j]):.0f}°/s 超过计划的 {self.allowed_speed[j]:.0f}°/s（轨迹的播放速度比预期快？）')
        fraction = np.abs(torque)/self.rated
        self.peak_torque_fraction = max(self.peak_torque_fraction, float(fraction.max()))
        self.over_torque = self.over_torque+1 if fraction.max() > TORQUE_FRACTION else 0
        if self.over_torque >= TORQUE_SAMPLES:
            j = int(fraction.argmax())
            raise RuntimeError(f'J{j+1} 传感器扭矩 {abs(torque[j]):.1f} N·m 超过额定 {self.rated[j]:g} 的 {TORQUE_FRACTION:.0%}（连续 {TORQUE_SAMPLES} 个样本）')
        if self.run_started_at is not None:
            elapsed = now-self.run_started_at
            low = max(0, int((elapsed-TRACK_WINDOW_S)*POINT_RATE_HZ))
            high = min(len(self.joints), int((elapsed+TRACK_WINDOW_S)*POINT_RATE_HZ)+1)
            if high <= low:
                low, high = len(self.joints)-1, len(self.joints)
            error = float(np.abs(self.joints[low:high]-q).max(axis=1).min())
            self.peak_track_deg = max(self.peak_track_deg, error)
            if error > TRACK_LIMIT_DEG:
                raise RuntimeError(f'手臂偏离计划轨迹 {error:.1f}°（上限 {TRACK_LIMIT_DEG:g}°，按 ±{TRACK_WINDOW_S:g} s 内最近的计划点算）')


def collect(backend, joints_deg, tags, label, out_dir, speed=1.0, emit=print):
    """Run the (possibly slowed) trajectory on the arm and save the collected data as <out_dir>/<LoadData|NoLoadData>.csv.

    Needs the arm in servo off at the first point. Raises on any problem; the arm is then stopped and servo off.
    """
    clock, sleep = backend.clock, backend.sleep
    name = ARM_NAMES[backend.arm]
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    data = backend._fresh()
    state, error = backend._status(data)
    if state != STATE_IDLE or error:
        raise RuntimeError(f'{name}{describe_state(state, error)}，本程序只从下伺服(0)且无错误开始')
    servo = backend.servo_errors()
    if any(servo):
        raise RuntimeError(f'{name}伺服错误码 {[hex(code) for code in servo]}，不开始')
    start = np.asarray(data['outputs'][backend.index]['fb_joint_pos'], dtype=float)
    off = np.abs(start-joints_deg[0])
    if off.max() > START_TOLERANCE_DEG:
        raise RuntimeError(f'{name}不在轨迹起点：J{int(off.argmax())+1} 差 {off.max():.1f}°（允许 {START_TOLERANCE_DEG:g}°）。'
                           f'先用 python -m marvin_arm.joint_move --to "{", ".join(f"{v:g}" for v in joints_deg[0])}" 走到起点')
    rated = np.asarray(backend.torque_limits(), dtype=float)
    if rated.shape != (7,) or not np.all(rated > 0):
        raise RuntimeError(f'控制器返回的关节额定扭矩无效：{rated.tolist()}，不开始')
    peak_speed = envelope(arm_model(backend.arm, backend.profile), joints_deg, stride=len(joints_deg))['peak_speed_deg_s']
    guards = Guards(joints_deg, rated, peak_speed, origin_deg=start)
    duration = len(joints_deg)/POINT_RATE_HZ
    sdk_version = int(backend.robot.SDK_version())
    ids = collect_ids(backend.arm, sdk_version)
    trajectory_file = out_dir/'trajectory.fmv'
    write_trajectory(trajectory_file, joints_deg, tags)
    samples, gathering, failure, finished_ok = [], False, None, False
    result = {'label': label, 'arm': backend.arm, 'speed': speed, 'duration_s': duration, 'points': len(joints_deg), 'started_utc': datetime.now(timezone.utc).isoformat(),
              'sdk_version': sdk_version, 'start_deg': start.tolist()}
    try:
        # The configured tool (config tool.B) first, as start_servo does: the run then also checks it, since the controller's
        # external-torque estimate (recorded below) stays near zero along the whole path only if the tool's numbers are right.
        tool = backend.tool_dynamics()
        backend._send(('set_tool', [0.0]*6, tool))
        backend._wait(lambda frame: (np.max(np.abs(np.asarray(frame['inputs'][backend.index]['tool_dyn'])-tool)) <= TOOL_TOLERANCE
                                     and np.max(np.abs(np.asarray(frame['inputs'][backend.index]['tool_kine']))) <= TOOL_TOLERANCE),
                      '写入工具参数')
        result['tool_dyn'] = tool
        backend._send(('set_state', STATE_PVT))
        backend._wait(lambda frame: backend._status(frame) == (STATE_PVT, 0), '进入 PVT 模式')
        result['upload_returned'] = repr(backend.robot.send_pvt_file(backend.arm, str(trajectory_file), PVT_ID))
        sleep(0.5)
        raw_batch(backend, lambda robot: robot.collect_data(GATHER_COLUMNS, ids, GATHER_ROWS))
        gathering = True
        sleep(0.5)
        sent_at = clock()
        backend._send(('set_pvt_id', PVT_ID))
        emit(f'{name}：PVT 轨迹已启动（约 {duration:.0f} s）。Ctrl+C 随时停止，急停在手边。')
        while True:
            frame = backend._fresh()
            now = clock()
            state, error = backend._status(frame)
            if error or state != STATE_PVT:
                raise RuntimeError(f'运行中{describe_state(state, error)}')
            output, run_state = frame['outputs'][backend.index], frame['inputs'][backend.index].get('pvt_run_state', 0)
            guards.check(now, output['fb_joint_pos'], output['fb_joint_vel'], output['fb_joint_sToq'], run_state)
            # columns: time, 7 positions, 7 sensor torques, pvt_run_state, 7 external-torque estimates of the controller
            samples.append([now-sent_at, *output['fb_joint_pos'], *output['fb_joint_sToq'], run_state,
                            *output.get('est_joint_force', [np.nan]*7)])
            elapsed = now-sent_at
            if guards.run_started_at is None and elapsed > START_TIMEOUT_S:
                raise RuntimeError(f'{START_TIMEOUT_S:g} s 内 PVT 没有开始运行（pvt_run_state={run_state}，手臂没动）：文件没传上去或控制器拒绝了')
            if guards.run_started_at is not None:
                ran = now-guards.run_started_at
                at_end = np.abs(np.asarray(output['fb_joint_pos'], dtype=float)-joints_deg[-1]).max() <= END_TOLERANCE_DEG
                still = np.abs(np.asarray(output['fb_joint_vel'], dtype=float)).max() < STILL_DEG_S
                if ran >= duration+END_MARGIN_S and at_end and still:
                    break
                if ran > duration+OVERRUN_S:
                    raise RuntimeError(f'轨迹应在 {duration:.0f} s 内结束，但超过 {OVERRUN_S:g} s 后手臂还没有停在终点（pvt_run_state={run_state}）')
            sleep(POLL_S)
        result['end_error_deg'] = float(np.abs(np.asarray(output['fb_joint_pos'], dtype=float)-joints_deg[-1]).max())
        raw_batch(backend, lambda robot: robot.stop_collect_data())
        gathering = False
        sleep(0.5)
        raw = out_dir/'raw.txt'
        result['save_returned'] = repr(backend.robot.save_collected_data_to_path(str(raw)))
        wait_for_file(raw, clock, sleep)
        finished_ok = True
    except BaseException as error:               # includes Ctrl+C: the arm must be stopped first, the error is raised afterwards
        failure = error
        emit(f'停止：{error}')
    finally:
        problems = shielded(lambda: shut_down(backend, gathering, emit))
    np.save(out_dir/'monitor.npy', np.array(samples))
    result.update(peak_tracking_deg=guards.peak_track_deg, peak_torque_fraction=guards.peak_torque_fraction,
                  peak_speed_deg_s=np.round(guards.peak_speed, 1).tolist(), shutdown_problems=problems, finished=finished_ok)
    (out_dir/'meta.json').write_text(json.dumps(result, ensure_ascii=False, indent=1)+'\n', encoding='utf-8')
    if failure is not None:
        raise failure
    csv = out_dir/('LoadData.csv' if label == 'load' else 'NoLoadData.csv')
    result['rows'] = raw_to_csv(out_dir/'raw.txt', csv)
    (out_dir/'meta.json').write_text(json.dumps(result, ensure_ascii=False, indent=1)+'\n', encoding='utf-8')
    return result


# --- identification (offline) -------------------------------------------------------------------------
def check_tool_dynamics(parameters, tool_length_m):
    """Plausibility of the 10 identified numbers [m, mcp(3), inertia(6: XX XY XZ YY YZ ZZ)]; returns a list of warnings."""
    warnings = []
    mass, first, inertia = parameters[0], np.asarray(parameters[1:4], dtype=float), np.asarray(parameters[4:10], dtype=float)
    if not mass > 0:
        warnings.append(f'质量 {mass:g} 不是正数')
        return warnings
    if mass > 6.0:
        warnings.append(f'质量 {mass:.2f} kg 超过 Marvin M6S 的 6 kg 负载')
    centre = first/mass
    if np.linalg.norm(centre) > tool_length_m+0.1:
        warnings.append(f'质心离法兰 {np.linalg.norm(centre)*100:.0f} cm（假设的手长只有 {tool_length_m*100:g} cm）：mcp 的单位可能是 mm，或辨识不可信')
    matrix = np.array([[inertia[0], inertia[1], inertia[2]], [inertia[1], inertia[3], inertia[4]], [inertia[2], inertia[4], inertia[5]]])
    if np.min(np.linalg.eigvalsh(matrix)) <= 0:
        warnings.append('惯量矩阵不是正定的')
    return warnings


def load_kine_module(profile=None):
    module_path, _ = sdk_paths(profile or load_profile())
    spec = importlib.util.spec_from_file_location('marvin_fx_kine', module_path.parent/'fx_kine.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def identify(load_csv, noload_csv, out_dir, tool_length_m=0.24, kine=None):
    """Run the SDK's identification on the two runs in a scratch copy of its data directory (the vendored copy stays untouched)."""
    for path in (load_csv, noload_csv):
        if not Path(path).is_file():
            raise FileNotFoundError(f'没有 {path}：先分别 collect --label load 和 --label noload')
    profile = load_profile()
    work = Path(out_dir)/'LoadData'
    (work/'CfgFile').mkdir(parents=True, exist_ok=True)
    source = sdk_paths(profile)[0].parent/LOAD_DATA_DIR/'CfgFile'
    for item in source.iterdir():
        shutil.copy2(item, work/'CfgFile'/item.name)
    shutil.copy2(load_csv, work/'LoadData.csv')
    shutil.copy2(noload_csv, work/'NoLoadData.csv')
    kine = kine or load_kine_module(profile).Marvin_Kine()
    result = kine.identify_tool_dyn(robot_type=1, ipath=str(work)+'/')
    if isinstance(result, str):
        raise RuntimeError(f'辨识失败：{result}')
    parameters = [float(value) for value in result[:10]]
    report = {'dynamics_m_mcp3_i6': parameters, 'load_csv': str(load_csv), 'noload_csv': str(noload_csv),
              'warnings': check_tool_dynamics(parameters, tool_length_m)}
    (Path(out_dir)/'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=1)+'\n', encoding='utf-8')
    return report


def arm_model(arm, profile=None):
    """The kinematic model of arm A or B (the left one through companion_profile, as joint_move --arm A does)."""
    profile = profile or load_profile()
    return MarvinModel(profile) if arm == 'B' else MarvinModel(companion_profile(profile))


def latest_run(label, speed=1.0, runs_dir=None, arm='B'):
    """Newest finished full-speed run of `label` on `arm` that has its CSV, as a directory (runs without an arm are B's)."""
    for directory in sorted(Path(runs_dir or RUNS_DIR).glob(f'*-{label}*'), reverse=True):
        meta = directory/'meta.json'
        csv = directory/('LoadData.csv' if label == 'load' else 'NoLoadData.csv')
        if meta.is_file() and csv.is_file():
            info = json.loads(meta.read_text(encoding='utf-8'))
            if (info.get('finished') and info.get('label') == label and info.get('arm', 'B') == arm
                    and abs(info.get('speed', 1.0)-speed) < 1e-9):
                return directory
    return None


# --- command line -------------------------------------------------------------------------------------
def prepare(speed, trajectory=None, arm='B'):
    trajectory = Path(trajectory or sdk_paths(load_profile())[0].parent/TRAJECTORIES[arm])
    joints, tags = load_trajectory(trajectory)
    joints, tags = slowed(joints, tags, speed)
    return trajectory, joints, tags


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    actions = parser.add_subparsers(dest='action', required=True)
    plan = actions.add_parser('plan', help='offline: print what the trajectory does to this arm')
    plan.add_argument('--tool-length-m', type=float, default=0.24)
    plan.add_argument('--speed', type=float, default=1.0)
    run = actions.add_parser('collect', help='MOVES THE ARM: run the trajectory and collect the data')
    run.add_argument('--label', choices=('load', 'noload'), required=True)
    run.add_argument('--speed', type=float, default=1.0, help='0.1..1; below 1 is a slow look at the clearance, not used for the identification')
    run.add_argument('--tool-length-m', type=float, default=0.24, help='only for the envelope printed before the run')
    run.add_argument('--wait-s', type=float, default=5.0, help='countdown before the arm starts, 0 = none')
    ident = actions.add_parser('identify', help='offline: identify the tool from the newest load and noload runs')
    ident.add_argument('--load', type=Path, help='run directory (default: the newest full-speed load run)')
    ident.add_argument('--noload', type=Path)
    ident.add_argument('--tool-length-m', type=float, default=0.24, help='for the plausibility check of the centre of mass')
    for action in (plan, run, ident):
        action.add_argument('--arm', choices=('A', 'B'), default='B', help='A = left arm, B = right arm (default)')
    args = parser.parse_args(argv)
    name = ARM_NAMES[args.arm]
    tag = '' if args.arm == 'B' else 'A-'          # B's directories keep their old names
    if args.action in ('plan', 'collect') and not 0.1 <= args.speed <= 1.0:
        parser.error('--speed must be in 0.1..1')
    if args.action == 'identify':
        runs = {'load': args.load or latest_run('load', arm=args.arm), 'noload': args.noload or latest_run('noload', arm=args.arm)}
        missing = [label for label, directory in runs.items() if directory is None]
        if missing:
            parser.error(f'{name}没有可用的 {" / ".join(missing)} 运行：先 collect --arm {args.arm}（全速、成功结束的）')
        out = RUNS_DIR/f'{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{tag}identify'
        out.mkdir(parents=True)
        report = identify(runs['load']/'LoadData.csv', runs['noload']/'NoLoadData.csv', out, args.tool_length_m)
        names = ['m (kg)', 'mcp_x', 'mcp_y', 'mcp_z', 'I_xx', 'I_xy', 'I_xz', 'I_yy', 'I_yz', 'I_zz']
        print(f'{name}工具动力学辨识结果（数值按 SDK 原样，未换算单位）：')
        for name, value in zip(names, report['dynamics_m_mcp3_i6']):
            print(f'  {name:8s} {value: .6f}')
        for warning in report['warnings']:
            print(f'  警告：{warning}')
        print(f'已保存 {out/"result.json"}')
        return
    trajectory, joints, tags = prepare(args.speed, arm=args.arm)
    model = arm_model(args.arm)
    info = envelope(model, joints, args.tool_length_m)
    if args.action == 'plan':
        print(describe_envelope(info, args.tool_length_m))
        print(f'起点 {np.round(joints[0], 2).tolist()}°；终点 {np.round(joints[-1], 2).tolist()}°；文件 SHA-256 {sha256(trajectory)[:16]}…\n'
              f'到起点：python -m marvin_arm.joint_move{"" if args.arm == "B" else " --arm A"} --to "{", ".join(f"{v:g}" for v in joints[0])}"（走完手臂下伺服，再 collect）')
        return
    if not info['inside_soft_limits']:
        parser.error('轨迹超出软限位，不运行')
    profile = load_profile()
    stamp = f'{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}'
    out = RUNS_DIR/(f'{stamp}-{tag}{args.label}'+('' if args.speed == 1.0 else f'-s{args.speed:g}'))
    backend = MarvinBackend(profile, load_sdk(profile), arm=args.arm)
    print(f'{name}{"带工具" if args.label == "load" else "不带工具"}运行'+('' if args.speed == 1.0 else f'（慢放 {args.speed:g}，数据不用于辨识）'))
    print(describe_envelope(info, args.tool_length_m))
    print(f'确认：急停在手边；手臂{"右" if args.arm == "B" else "左"}侧约 1.1 m、下方约 0.7 m 内没有人和物（以上面打印的扫过空间为准）；'
          '夹爪/手指固定不动、线缆够长不会被拉住。')
    def terminate(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    backend.connect()
    try:
        validate_identity(backend.identity(), profile)
        for left in range(int(args.wait_s), 0, -1):
            print(f'  {left} 秒后开始，Ctrl+C 取消…', flush=True)
            time.sleep(1)
        result = collect(backend, joints, tags, args.label, out, args.speed)
        print(f'完成：{result["rows"]} 行数据 → {out}\n'
              f'  最大偏离计划轨迹 {result["peak_tracking_deg"]:.2f}°；最大扭矩占额定 {result["peak_torque_fraction"]:.0%}；终点误差 {result["end_error_deg"]:.2f}°\n'
              f'  {name}已下伺服（抱闸），停在轨迹终点。')
    except (RuntimeError, ValueError, KeyboardInterrupt) as problem:
        print(f'未完成：{problem or "已取消"}；手臂已停止并下伺服。记录（如有）在 {out}', flush=True)
        sys.exit(1)
    finally:
        backend.disconnect()


if __name__ == '__main__':
    main()
