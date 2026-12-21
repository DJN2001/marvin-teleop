"""Record episodes at the dataset fps (30) from the cameras and the teleop state stream, into raw episode folders.

Runs in the GUI process (nero_vr). Each tick takes the newest frame of every camera and the newest teleop message
(as LeRobot's record loop does with async_read), so all three images and the joints of a frame are at most one
camera period apart; how old each one was is kept per frame. Images go to PNG on a thread pool (compression 1,
4 threads per camera, as LeRobot does), the vectors to frames.npz when the episode is saved.

Raw episode folder (data/raw/<dataset>/episode_000012/):
  episode.json   task, fps, cameras, names, frame count, staleness statistics, conversion status
  frames.npz     t, state (n,16), action (n,16), state_age_s, cam_age_s (n,c), cam_seq (n,c), gripper_pos_deg (n,2)
  images/<camera>/000000.png ...   RGB as written by cv2 (BGR on disk, the normal PNG colour order)
data_collect/convert.py turns these into a LeRobot dataset.
"""
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import threading
import time

import cv2
import numpy as np

from . import features

EPISODE_FORMAT = 'episode_{:06d}'
RAW_VERSION = 1


def episode_dirs(raw_dir):
    raw_dir = Path(raw_dir)
    if not raw_dir.is_dir():
        return []
    return sorted(p for p in raw_dir.iterdir() if p.is_dir() and p.name.startswith('episode_') and p.name[8:].isdigit())


def next_index(raw_dir):
    dirs = episode_dirs(raw_dir)
    return 0 if not dirs else int(dirs[-1].name[8:])+1


def read_episode(path):
    try:
        return json.loads((Path(path)/'episode.json').read_text(encoding='utf-8'))
    except (FileNotFoundError, json.JSONDecodeError):
        return None


def write_episode(path, meta):
    path = Path(path)/'episode.json'
    temporary = path.with_name('.episode.json.tmp')
    temporary.write_text(json.dumps(meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    temporary.replace(path)


class EpisodeRecorder:
    """start() → frames at fps on a thread → stop() → save() or discard(). One episode at a time."""

    def __init__(self, settings, cameras, receiver, raw_dir, clock=time.monotonic, on_auto_stop=None):
        self.settings, self.cameras, self.receiver, self.raw_dir = settings, dict(cameras), receiver, Path(raw_dir)
        self.fps = int(settings['dataset']['fps'])
        limit = settings['dataset'].get('episode_time_s')
        self.limit_s = float(limit) if limit else None        # None: no limit, the operator ends the episode
        self.min_free_gb = float(settings.get('min_free_disk_gb', 5))
        self.max_state_age = float(settings['state_stream']['max_age_s'])
        self.max_frame_age = float(settings['max_frame_age_s'])
        self.threads = int(settings.get('image_writer_threads_per_camera', 4))*max(1, len(self.cameras))
        self.clock, self.on_auto_stop = clock, on_auto_stop
        self.thread = self.pool = self.path = None
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        self.rows = {key: [] for key in ('t', 'state', 'action', 'state_age_s', 'cam_age_s', 'cam_seq', 'gripper_pos_deg')}
        self.flags = {'state_from_command': 0, 'no_gripper': 0}
        self.futures, self.write_errors = [], []
        self.task = self.mode = self.started_wall = None
        self.stop_reason = None
        self.late_ticks = 0
        self.last_state = self.last_action = None
        self.missing_state = 0
        self.source_trace = self.source_t0 = self.source_t1 = None     # the teleop trace rows this episode covers
        self.extra = {}                                                 # more episode.json fields (the GUI's replay series)

    # --- state ---
    @property
    def recording(self):
        return self.thread is not None and self.thread.is_alive()

    @property
    def frames(self):
        with self.lock:
            return len(self.rows['t'])

    def pending_writes(self):
        return sum(1 for f in self.futures if not f.done())

    def ready(self):
        """None when an episode can start, else why not (camera without image, no / stale teleop state, missing arm)."""
        if self.recording or self.path is not None:
            return '上一段还没保存或丢弃'
        for name, camera in self.cameras.items():
            frame, stamp, _ = camera.latest()
            if frame is None:
                return f'相机 {name} 还没有图像'
            if self.clock()-stamp > self.max_frame_age*5:
                return f'相机 {name} 的图像停了（{self.clock()-stamp:.1f} s 没有新帧）'
        message, age = self.receiver.get()
        if message is None:
            return '收不到遥操状态：先在 GUI 里启动遥操（会自动带 --publish-state）'
        if age > 0.5:
            return f'遥操状态 {age:.1f} s 没更新（遥操停了？）'
        try:
            features.vectors(message)
        except features.MissingData as error:
            return str(error)
        return None

    # --- episode ---
    def start(self, task):
        problem = self.ready()
        if problem:
            raise RuntimeError(problem)
        self.reset()
        self.task = task.strip() or self.settings['dataset']['task']
        self.raw_dir.mkdir(parents=True, exist_ok=True)
        index = next_index(self.raw_dir)
        self.path = self.raw_dir/EPISODE_FORMAT.format(index)
        for name in self.cameras:
            (self.path/'images'/name).mkdir(parents=True, exist_ok=False)
        self.started_wall = datetime.now(timezone.utc).isoformat()
        self.pool = ThreadPoolExecutor(max_workers=self.threads, thread_name_prefix='png')
        self.stop_event.clear()
        self.thread = threading.Thread(target=self._run, name='recorder', daemon=True)
        self.thread.start()
        return index

    def _run(self):
        period = 1/self.fps
        started = deadline = self.clock()
        names = list(self.cameras)
        while not self.stop_event.is_set():
            now = self.clock()
            if self.limit_s and now-started >= self.limit_s:
                self.stop_reason = f'到达每段上限 {self.limit_s:g} s'
                break
            if len(self.rows['t']) % 150 == 149 and shutil.disk_usage(self.raw_dir).free/1e9 < self.min_free_gb:
                self.stop_reason = f'磁盘剩余空间不足 {self.min_free_gb:g} GB，自动停止录制'
                break
            message, age = self.receiver.get()
            if message is None or age > 1.0:
                self.stop_reason = '遥操状态中断超过 1 s（遥操停了？），自动停止录制'
                break
            try:
                state, action, flags = features.vectors(message)
                self.last_state, self.last_action = state, action
            except features.MissingData as error:
                if self.last_state is None:
                    self.stop_reason = str(error)
                    break
                state, action, flags = self.last_state, self.last_action, {}
                self.missing_state += 1
            for key, value in flags.items():
                self.flags[key] += bool(value)
            index = len(self.rows['t'])
            ages, seqs = [], []
            for name in names:
                frame, stamp, seq = self.cameras[name].latest()
                ages.append(now-stamp)
                seqs.append(seq)
                target = self.path/'images'/name/f'{index:06d}.png'
                self.futures.append(self.pool.submit(self._write, target, frame))
            grippers = message.get('grippers') or {}
            positions = [((grippers.get(arm) or {}).get('position_deg')) for _, arm in features.ARMS]
            with self.lock:
                self.rows['t'].append(now-started)
                self.rows['state'].append(state)
                self.rows['action'].append(action)
                self.rows['state_age_s'].append(age)
                self.rows['cam_age_s'].append(ages)
                self.rows['cam_seq'].append(seqs)
                self.rows['gripper_pos_deg'].append([np.nan if p is None else p for p in positions])
            self.mode = message.get('mode')
            if message.get('time_s') is not None and message.get('trace'):
                if self.source_t0 is None:
                    self.source_t0, self.source_trace = message['time_s'], message['trace']
                self.source_t1 = message['time_s']
            if len(self.futures) > 2000:
                self.futures = [f for f in self.futures if not f.done()]
            deadline += period
            wait = deadline-self.clock()
            if wait > 0:
                time.sleep(wait)
            else:
                self.late_ticks += 1
                if wait < -period:
                    deadline = self.clock()          # fell a whole frame behind: do not burst to catch up
        if self.stop_reason and self.on_auto_stop is not None:
            self.on_auto_stop(self.stop_reason)

    def _write(self, target, frame):
        try:
            if not cv2.imwrite(str(target), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError('cv2.imwrite returned False')
        except Exception as error:                       # noqa: BLE001
            self.write_errors.append(f'{target.name}: {error}')

    def stop(self):
        """Stop taking frames (the episode stays in memory/disk until save() or discard())."""
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=5.0)
        self.thread = None

    def summary(self):
        """Counts for the GUI and episode.json."""
        with self.lock:
            n = len(self.rows['t'])
            if not n:
                return {'frames': 0}
            cam_age = np.asarray(self.rows['cam_age_s'], dtype=float)
            seq = np.asarray(self.rows['cam_seq'])
            state_age = np.asarray(self.rows['state_age_s'], dtype=float)
            t = np.asarray(self.rows['t'])
        repeated = (np.diff(seq, axis=0) == 0).sum(axis=0) if n > 1 else np.zeros(len(self.cameras), int)
        names = list(self.cameras)
        return {
            'frames': n, 'duration_s': round(float(t[-1]) + 1/self.fps, 3),
            'mean_interval_ms': round(float(np.diff(t).mean()*1000), 2) if n > 1 else None,
            'max_interval_ms': round(float(np.diff(t).max()*1000), 2) if n > 1 else None,
            'late_ticks': self.late_ticks,
            'state_stale_frames': int((state_age > self.max_state_age).sum()),
            'state_missing_frames': self.missing_state,
            'image_stale_frames': {name: int((cam_age[:, i] > self.max_frame_age).sum()) for i, name in enumerate(names)},
            'image_repeated_frames': {name: int(repeated[i]) for i, name in enumerate(names)},
            'max_image_age_ms': {name: round(float(cam_age[:, i].max()*1000), 1) for i, name in enumerate(names)},
            'state_from_command_frames': self.flags['state_from_command'],
            'no_gripper_frames': self.flags['no_gripper'],
        }

    def warnings(self, summary):
        """Human-readable problems with the episode (empty list when it looks fine)."""
        n = summary.get('frames', 0)
        if not n:
            return ['一帧都没有录到']
        limit = float(self.settings.get('max_bad_fraction', 0.05))*n
        out = []
        if summary['state_stale_frames'] > limit:
            out.append(f"{summary['state_stale_frames']} 帧的关节状态过期（>{self.max_state_age*1000:.0f} ms）")
        for name, count in summary['image_stale_frames'].items():
            if count > limit:
                out.append(f'{name} 有 {count} 帧图像过期（>{self.max_frame_age*1000:.0f} ms）')
        for name, count in summary['image_repeated_frames'].items():
            if count > limit:
                out.append(f'{name} 有 {count} 帧和上一帧是同一张图（相机掉帧）')
        if summary['late_ticks'] > limit:
            out.append(f"采样循环 {summary['late_ticks']} 次没赶上 {self.fps} Hz")
        if summary['state_from_command_frames']:
            out.append(f"{summary['state_from_command_frames']} 帧没有实测关节（离线预览），state 用的是指令值")
        if summary['no_gripper_frames']:
            out.append(f"{summary['no_gripper_frames']} 帧没有夹爪数据（--no-gripper？），夹爪记为张开 0")
        if self.write_errors:
            out.append(f'{len(self.write_errors)} 张图写盘失败，例如 {self.write_errors[0]}')
        return out

    def save(self):
        """Wait for the PNGs, write frames.npz and episode.json. Returns (path, summary, warnings)."""
        if self.path is None:
            raise RuntimeError('没有正在录的片段')
        self.stop()
        self.pool.shutdown(wait=True)
        summary = self.summary()
        warnings = self.warnings(summary)
        if not summary['frames']:
            self.discard()
            raise RuntimeError('一帧都没有录到，已丢弃')
        with self.lock:
            arrays = {key: np.asarray(value, dtype=np.float32 if key in ('state', 'action') else np.float64)
                      for key, value in self.rows.items() if key != 'cam_seq'}
            arrays['cam_seq'] = np.asarray(self.rows['cam_seq'], dtype=np.int64)
        np.savez(self.path/'frames.npz', **arrays)
        meta = {
            'raw_version': RAW_VERSION, 'dataset': self.raw_dir.name, 'episode': int(self.path.name[8:]),
            'task': self.task, 'fps': self.fps, 'created_utc': self.started_wall, 'mode': self.mode,
            'robot_type': self.settings['dataset']['robot_type'],
            'cameras': {name: {'type': cam.kind, 'serial': cam.serial, 'width': cam.width, 'height': cam.height,
                               'controls': dict(cam.controls)}
                        for name, cam in self.cameras.items()},
            'names': features.NAMES, 'units': 'joints in degrees, gripper 0 open / 1 closed',
            'summary': summary, 'warnings': warnings, 'converted': None,
            # The teleop trace rows this episode was recorded from (drive-*.jsonl, row time_s): lets the GUI replay it.
            'source': (None if self.source_t0 is None or self.mode != 'hardware' else
                       {'trace': self.source_trace, 'time_s': [self.source_t0, self.source_t1]}),
            **self.extra,
        }
        write_episode(self.path, meta)
        path, self.path, self.pool = self.path, None, None
        return path, summary, warnings

    def discard(self):
        """Throw the current episode away (recording or stopped)."""
        self.stop()
        if self.pool is not None:
            self.pool.shutdown(wait=True)
        if self.path is not None and self.path.exists():
            shutil.rmtree(self.path)
        self.path = self.pool = None
        self.reset()
