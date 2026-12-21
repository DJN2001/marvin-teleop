"""Data collection: state stream, frame vectors, recorder (fake cameras), conversion to a real LeRobot dataset."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cameras import make_camera  # noqa: E402
from data_collect import features  # noqa: E402
from data_collect.recorder import EpisodeRecorder, episode_dirs, read_episode  # noqa: E402
from marvin_arm.state_stream import StatePublisher, StateReceiver, parse_address  # noqa: E402

LEROBOT_PYTHON = Path('/home/robot/miniforge3/envs/lerobot/bin/python')


def free_port():
    import socket
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def snapshot(t, left=True, measured=True, grippers=True):
    q = [float(np.sin(t+i)) * 10 for i in range(7)]
    row = {'state': 'FOLLOWING', 'q_deg': q, 'feedback_q_deg': [v-0.5 for v in q] if measured else None}
    if left:
        row['left_arm'] = {'state': 'FOLLOWING', 'q_deg': [-v for v in q],
                           'feedback_q_deg': [-v+0.5 for v in q] if measured else None}
    if grippers:
        row['grippers'] = {'A': {'closed': True, 'applied': 'close', 'position_deg': 3.0, 'error': None},
                           'B': {'closed': True, 'applied': 'open', 'position_deg': 80.0, 'error': None}}
    return row


class FakeStream:
    """Publishes like drive.py would, at 100 Hz, on a thread."""

    def __init__(self, address, **kwargs):
        self.publisher = StatePublisher(address, 'hardware')
        self.kwargs, self.stop_event = kwargs, threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        seq = 0
        while not self.stop_event.is_set():
            self.publisher.publish(seq, snapshot(time.monotonic(), **self.kwargs))
            seq += 1
            time.sleep(0.01)

    def close(self):
        self.stop_event.set()
        self.thread.join()
        self.publisher.close()


def settings(root, episode_s=1.0):
    return {
        'dataset': {'root': str(root), 'name': 'test_set', 'repo_owner': 'local', 'task': 'test task', 'fps': 30,
                    'episode_time_s': episode_s, 'robot_type': 'marvin_m6s_dual', 'auto_convert': False,
                    'delete_raw_images_after_convert': True},
        'cameras': {name: {'type': 'fake', 'width': 64, 'height': 48, 'fps': 30}
                    for name in ('cam_high', 'cam_left_wrist', 'cam_right_wrist')},
        'state_stream': {'address': '127.0.0.1:0', 'max_age_s': 0.1},
        'max_frame_age_s': 0.1, 'max_bad_fraction': 0.05, 'image_writer_threads_per_camera': 2,
        'lerobot_python': str(LEROBOT_PYTHON),
    }


class StateStreamTest(unittest.TestCase):
    def test_round_trip(self):
        address = f'127.0.0.1:{free_port()}'
        receiver = StateReceiver(address)
        publisher = StatePublisher(address, 'pico-preview')
        try:
            publisher.publish(7, snapshot(0.0))
            deadline = time.monotonic()+2
            while receiver.get()[0] is None and time.monotonic() < deadline:
                time.sleep(0.01)
            message, age = receiver.get()
            self.assertEqual(message['seq'], 7)
            self.assertEqual(message['mode'], 'pico-preview')
            self.assertEqual(set(message['arms']), {'A', 'B'})
            self.assertLess(age, 1.0)
        finally:
            publisher.close()
            receiver.close()

    def test_publish_without_listener_never_raises(self):
        publisher = StatePublisher(f'127.0.0.1:{free_port()}', 'hardware')
        for i in range(50):
            publisher.publish(i, snapshot(0.0))
        publisher.publish(51, {'not': 'a snapshot'})        # bad input only counts as a failure
        publisher.close()

    def test_parse_address(self):
        self.assertEqual(parse_address('127.0.0.1:47300'), ('127.0.0.1', 47300))
        for bad in ('47300', 'localhost:', 'x:99999'):
            with self.assertRaises(ValueError):
                parse_address(bad)


class FeatureTest(unittest.TestCase):
    def message(self, **kwargs):
        from marvin_arm.state_stream import arm_entry, gripper_entries
        row = snapshot(1.0, **kwargs)
        arms = {'B': arm_entry(row)}
        if row.get('left_arm'):
            arms['A'] = arm_entry(row['left_arm'])
        return {'arms': arms, 'grippers': gripper_entries(row.get('grippers'))}

    def test_layout_left_first(self):
        state, action, flags = features.vectors(self.message())
        self.assertEqual(state.shape, (16,))
        self.assertEqual(state.dtype, np.float32)
        row = snapshot(1.0)
        np.testing.assert_allclose(action[:7], row['left_arm']['q_deg'], atol=1e-3)
        np.testing.assert_allclose(state[8:15], row['feedback_q_deg'], atol=1e-3)
        self.assertEqual((state[7], action[7]), (1.0, 1.0))      # left: applied close, asked close
        self.assertEqual((state[15], action[15]), (0.0, 1.0))    # right: asked to close, not applied yet
        self.assertEqual(features.NAMES[0], 'left_j1.pos')
        self.assertEqual(features.NAMES[15], 'right_gripper.pos')
        self.assertFalse(any(flags.values()))

    def test_preview_uses_command_and_missing_gripper_is_open(self):
        state, action, flags = features.vectors(self.message(measured=False, grippers=False))
        np.testing.assert_array_equal(state[:7], action[:7])
        self.assertTrue(flags['state_from_command'] and flags['no_gripper'])
        self.assertEqual(state[7], 0.0)

    def test_missing_left_arm_refused(self):
        with self.assertRaises(features.MissingData):
            features.vectors(self.message(left=False))


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.settings = settings(self.root)
        self.address = f'127.0.0.1:{free_port()}'
        self.receiver = StateReceiver(self.address)
        self.cameras = {name: make_camera(name, spec) for name, spec in self.settings['cameras'].items()}
        for camera in self.cameras.values():
            camera.start()
        self.raw = self.root/'raw/test_set'

    def tearDown(self):
        for camera in self.cameras.values():
            camera.stop()
        self.receiver.close()
        self.tmp.cleanup()

    def record(self, seconds=None):
        stream = FakeStream(self.address)
        try:
            time.sleep(0.1)
            recorder = EpisodeRecorder(self.settings, self.cameras, self.receiver, self.raw)
            self.assertIsNone(recorder.ready())
            recorder.start('pick')
            if seconds is None:
                recorder.thread.join(timeout=5)               # until the episode limit
            else:
                time.sleep(seconds)
                recorder.stop()
            return recorder, recorder.save()
        finally:
            stream.close()

    def test_png_keeps_rgb_order(self):
        from PIL import Image
        image = np.zeros((4, 4, 3), dtype=np.uint8)
        image[..., 0] = 200                                   # pure red in RGB
        recorder = EpisodeRecorder(self.settings, self.cameras, self.receiver, self.raw)
        target = self.root/'red.png'
        recorder._write(target, image)
        np.testing.assert_array_equal(np.asarray(Image.open(target).convert('RGB')), image)

    def test_refuses_without_stream(self):
        recorder = EpisodeRecorder(self.settings, self.cameras, self.receiver, self.raw)
        self.assertIn('收不到遥操状态', recorder.ready())
        with self.assertRaises(RuntimeError):
            recorder.start('x')

    def test_no_limit_by_default_keeps_recording_until_stopped(self):
        self.settings['dataset']['episode_time_s'] = None
        recorder, (path, summary, warnings) = self.record(seconds=1.5)
        self.assertIsNone(recorder.stop_reason)
        self.assertTrue(43 <= summary['frames'] <= 47, summary)

    def test_episode_written_at_30fps_until_the_limit(self):
        recorder, (path, summary, warnings) = self.record()
        self.assertEqual(recorder.stop_reason, '到达每段上限 1 s')
        self.assertTrue(29 <= summary['frames'] <= 31, summary)
        self.assertAlmostEqual(summary['mean_interval_ms'], 33.33, delta=1.5)
        meta = read_episode(path)
        self.assertEqual(meta['episode'], 0)
        self.assertEqual(meta['task'], 'pick')
        self.assertEqual(meta['names'], features.NAMES)
        frames = np.load(path/'frames.npz')
        self.assertEqual(frames['state'].shape, (summary['frames'], 16))
        for name in self.cameras:
            self.assertEqual(len(list((path/'images'/name).glob('*.png'))), summary['frames'])
        self.assertEqual(warnings, [])

    def test_camera_controls_are_applied_on_start_and_recorded_in_the_episode(self):
        from cameras.fake import FakeCamera
        camera = FakeCamera('cam_x', 64, 48, 30, controls={'auto': False, 'exposure': 80, 'gain': 5})
        camera.start()
        try:
            self.assertEqual(camera.control_info()['exposure'][3], 80)
            camera.set_controls(exposure=120)
            self.assertEqual(camera.controls, {'auto': False, 'exposure': 120, 'gain': 5})
            self.assertEqual(camera.control_info()['exposure'][3], 120)
        finally:
            camera.stop()
        plain = FakeCamera('cam_y', 64, 48, 30)
        plain.start()
        try:
            self.assertEqual(plain.controls, {})                       # nothing is changed unless asked
        finally:
            plain.stop()

    def test_the_episode_remembers_which_teleop_trace_rows_it_covers(self):
        from marvin_arm.state_stream import arm_entry
        publisher = StatePublisher(self.address, 'hardware', trace='drive-x.jsonl')
        stop = threading.Event()

        def run():
            seq = 0
            while not stop.is_set():
                row = snapshot(time.monotonic())
                publisher.publish(seq, row, time_s=1000.0+seq*0.01)
                seq += 1
                time.sleep(0.01)
        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        try:
            time.sleep(0.1)
            recorder = EpisodeRecorder(self.settings, self.cameras, self.receiver, self.raw)
            recorder.start('pick')
            time.sleep(0.4)
            recorder.stop()
            path, summary, _ = recorder.save()
        finally:
            stop.set()
            thread.join()
            publisher.close()
        source = read_episode(path)['source']
        self.assertEqual(source['trace'], 'drive-x.jsonl')
        t0, t1 = source['time_s']
        self.assertTrue(1000.0 <= t0 < t1, source)
        self.assertAlmostEqual(t1-t0, summary['duration_s'], delta=0.25)
        # a stream without trace information (the demo, an older drive) leaves it empty
        recorder, (path, _, _) = self.record(seconds=0.3)
        self.assertIsNone(read_episode(path)['source'])

    def test_discard_and_next_index(self):
        stream = FakeStream(self.address)
        try:
            time.sleep(0.1)
            recorder = EpisodeRecorder(self.settings, self.cameras, self.receiver, self.raw)
            recorder.start('a')
            time.sleep(0.2)
            recorder.discard()
            self.assertEqual(list(self.raw.iterdir()), [])
            self.assertEqual(recorder.start('b'), 0)
            time.sleep(0.2)
            recorder.stop()
            recorder.save()
            self.assertEqual(recorder.start('c'), 1)
            recorder.stop()
            recorder.save()
        finally:
            stream.close()

    @unittest.skipUnless(LEROBOT_PYTHON.exists(), 'lerobot env missing')
    def test_delete_a_converted_episode_from_the_dataset(self):
        for _ in range(3):
            self.record(seconds=0.4)
        config = self.root/'collect.yaml'
        config.write_text(yaml.safe_dump(self.settings), encoding='utf-8')
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}

        def run(module, *args):
            return subprocess.run([str(LEROBOT_PYTHON), '-m', module, '--config', str(config), *args],
                                  cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
        self.assertEqual(run('data_collect.convert').returncode, 0)
        frames = [read_episode(p)['summary']['frames'] for p in episode_dirs(self.raw)]
        self.assertEqual(len(frames), 3)
        # Out of range: refused, nothing changes.
        refused = run('data_collect.delete', '--episodes', '5')
        self.assertNotEqual(refused.returncode, 0)
        self.assertEqual(len(episode_dirs(self.raw)), 3)
        # Delete the middle one.
        result = run('data_collect.delete', '--episodes', '1')
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertEqual([p.name for p in episode_dirs(self.raw)], ['episode_000000', 'episode_000002'])
        self.assertEqual([read_episode(p)['converted']['episode_index'] for p in episode_dirs(self.raw)], [0, 1])
        self.assertFalse((self.raw/'.delete-journal.json').exists())
        self.assertFalse((self.root/'backup').exists())                     # permanent: nothing is kept
        self.assertEqual([p.name for p in (self.root/'lerobot').iterdir()], ['test_set'])
        check = f"""
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset('local/test_set', root={str(self.root/'lerobot/test_set')!r})
print('EPISODES', ds.meta.total_episodes, 'FRAMES', ds.meta.total_frames)
print('LAST', tuple(ds[len(ds)-1]['observation.images.cam_high'].shape))
"""
        out = subprocess.run([str(LEROBOT_PYTHON), '-c', check], cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
        self.assertIn(f'EPISODES 2 FRAMES {frames[0]+frames[2]}', out.stdout, out.stdout+out.stderr)
        self.assertIn('LAST (3, 48, 64)', out.stdout)          # the fake cameras are 64x48
        # Converting again adds nothing, and a new episode would continue at index 2.
        again = run('data_collect.convert')
        self.assertIn('没有待转换的片段', again.stdout)

    @unittest.skipUnless(LEROBOT_PYTHON.exists(), 'lerobot env missing')
    def test_convert_to_lerobot_dataset(self):
        for _ in range(2):
            self.record(seconds=0.4)
        config = self.root/'collect.yaml'
        config.write_text(yaml.safe_dump(self.settings), encoding='utf-8')
        env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
        result = subprocess.run([str(LEROBOT_PYTHON), '-m', 'data_collect.convert', '--config', str(config)],
                                cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertEqual(len(episode_dirs(self.raw)), 2)
        for path in episode_dirs(self.raw):
            meta = read_episode(path)
            self.assertIsNotNone(meta['converted'])
            self.assertFalse((path/'images').exists())       # deleted after conversion
        # Running again adds nothing.
        again = subprocess.run([str(LEROBOT_PYTHON), '-m', 'data_collect.convert', '--config', str(config)],
                               cwd=ROOT, env=env, capture_output=True, text=True, timeout=600)
        self.assertIn('没有待转换的片段', again.stdout)
        check = f"""
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset('local/test_set', root={str(self.root/'lerobot/test_set')!r})
print('EPISODES', ds.meta.total_episodes, 'FRAMES', ds.meta.total_frames, 'FPS', ds.fps)
item = ds[0]
print('STATE', tuple(item['observation.state'].shape), 'IMG', tuple(item['observation.images.cam_high'].shape))
print('KEYS', sorted(k for k in ds.meta.features if k.startswith('observation') or k == 'action'))
"""
        result = subprocess.run([str(LEROBOT_PYTHON), '-c', check], cwd=self.root, env=env,
                                capture_output=True, text=True, timeout=300)
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('EPISODES 2', result.stdout)
        self.assertIn('FPS 30', result.stdout)
        self.assertIn('STATE (16,)', result.stdout)
        self.assertIn('IMG (3, 48, 64)', result.stdout)


class DrivePublishTest(unittest.TestCase):
    def test_simulation_publishes_every_cycle(self):
        from marvin_arm import drive
        address = f'127.0.0.1:{free_port()}'
        receiver = StateReceiver(address)
        seen = []
        original = StatePublisher.publish

        def spy(self, seq, snap, main_arm='B', **kwargs):
            seen.append(seq)
            return original(self, seq, snap, main_arm, **kwargs)
        try:
            with tempfile.TemporaryDirectory() as directory, \
                    patch.object(StatePublisher, 'publish', spy), \
                    patch.object(sys, 'argv', ['drive', '--publish-state', address,
                                               '--out', str(Path(directory, 'drive-test.jsonl'))]), \
                    patch('builtins.print'):
                drive.main()
            deadline = time.monotonic()+2
            while receiver.get()[0] is None and time.monotonic() < deadline:
                time.sleep(0.01)
            message, _ = receiver.get()
            self.assertGreater(len(seen), 10)
            self.assertEqual(seen[:3], [0, 1, 2])
            self.assertEqual(message['mode'], 'simulation')
            self.assertEqual(len(message['arms']['B']['cmd_deg']), 7)
        finally:
            receiver.close()





class StubRunner:
    """Stands in for the ScriptRunner of the arm scripts: 'runs' a scripted replay (phases published like playback.py)."""

    def __init__(self, address, script):
        self.address, self.script = address, script           # script: [(phase, seconds)]; ends without 'finish' = a replay that died
        self.running, self.label, self.commands = False, '', []
        self.stopped = threading.Event()

    def start(self, label, command, nice=0):
        self.label = label
        self.commands.append(command)
        self.running = True
        self.stopped.clear()
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self, grace_s=15.0):
        self.stopped.set()

    def _run(self):
        publisher = StatePublisher(self.address, 'hardware')
        seq = 0
        try:
            for phase, seconds in self.script:
                end = time.monotonic()+seconds
                while time.monotonic() < end and not self.stopped.is_set():
                    row = snapshot(time.monotonic())
                    from marvin_arm.state_stream import arm_entry
                    publisher.publish_arms(seq, {'A': arm_entry(row['left_arm']), 'B': arm_entry(row)}, None, phase=phase)
                    seq += 1
                    time.sleep(0.01)
            end = time.monotonic()+0.3                        # closing the arms
            while time.monotonic() < end and not self.stopped.is_set():
                time.sleep(0.01)
        finally:
            publisher.close()
            self.running = False


class ReplaySeriesTest(unittest.TestCase):
    """回放采集 in the offscreen window with a scripted replay process: record at settle, stop at finish, ask, wait, repeat."""

    def setUp(self):
        try:
            from PySide6.QtWidgets import QApplication
        except ImportError:
            self.skipTest('PySide6 missing')
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        for key in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR'):
            os.environ.pop(key, None)
        from data_collect import settings as cs
        from teleop_gui.app import MainWindow
        self.app = QApplication.instance() or QApplication([])
        self.tmp = tempfile.TemporaryDirectory()
        config = cs.load()
        config['dataset'].update(root=self.tmp.name, name='replay_test', auto_convert=False)
        config['state_stream']['address'] = f'127.0.0.1:{free_port()}'
        self.window = MainWindow(config, demo=True)
        self.window.demo_stream.close()                       # the scripted replay is the only sender
        self.window.demo_stream = None
        self.window.dataset_card.auto.setChecked(False)
        self.window.camera_card.detect()
        self.window.camera_card.open_cameras()
        self.addCleanup(self.tmp.cleanup)
        self.addCleanup(self.close_window)

    def close_window(self):
        # closeEvent asks a question while an arm script "runs": let the scripted one finish first
        runner = self.window.arm_runner
        if hasattr(runner, 'stopped'):
            runner.stopped.set()
        end = time.monotonic()+3
        while getattr(runner, 'running', False) and time.monotonic() < end:
            self.app.processEvents()
            time.sleep(0.01)
        self.window.close()

    def spin(self, seconds=None, until=None, limit=15.0):
        end = time.monotonic()+(limit if until else seconds)
        while time.monotonic() < end:
            self.app.processEvents()
            if until and until():
                return True
            time.sleep(0.01)
        return not until

    def decide(self, save=True):
        collect = self.window.collect
        self.assertTrue(self.spin(until=lambda: collect.dialog is not None), 'the 保存/丢弃 question never came')
        collect.dialog.reject()                               # 稍后决定: the buttons then decide
        self.spin(0.1)
        (collect.save if save else collect.discard)()

    def test_a_series_records_every_replay_asks_each_time_and_waits_for_the_operator(self):
        window, collect = self.window, self.window.collect
        window.arm_runner = StubRunner(window.address, [('approach', 0.3), ('settle', 0.3), ('play', 0.6), ('finish', 0.4)])
        collect.series.begin('episode_000000', Path('/x/drive.jsonl'), (10.0, 12.0), 2, 1.0)
        command = window.arm_runner.commands[0]
        for part in ('--enable-motion', '--publish-state', '--from-time', '--to-time', '--arms', 'both'):
            self.assertIn(part, command)
        self.assertNotIn('--servo-mode', command)                          # impedance is the default
        self.spin(0.2)                                                     # the window's timer refreshes the buttons
        self.assertFalse(window.teleop_card.start_button.isEnabled())      # the series owns the arms
        self.assertTrue(self.spin(until=lambda: collect.recorder is not None and collect.recorder.recording))
        self.assertIn('回放', window.record_card.detail.text())
        self.assertTrue(self.spin(until=lambda: collect.dialog is not None))   # stopped at 'finish' by itself, then asked
        self.assertFalse(collect.recorder.recording)
        collect.dialog.reject()
        self.spin(0.1)
        self.assertEqual([p for p in episode_dirs(self.tmp_raw()) if read_episode(p)], [])   # nothing saved before the answer
        collect.save()
        self.assertTrue(self.spin(until=lambda: collect.series.state == 'wait'))
        self.assertTrue(window.record_card.start_button.isEnabled())       # 继续下一次
        self.assertFalse(window.camera_card.open_button.isEnabled())       # cameras stay while the series lasts
        self.spin(0.3)
        self.assertEqual(collect.series.state, 'wait')                     # it really waits: no second replay by itself
        self.assertEqual(len(window.arm_runner.commands), 1)
        collect.toggle()                                                   # Space: the next repetition
        self.assertEqual(len(window.arm_runner.commands), 2)
        self.assertTrue(self.spin(until=lambda: collect.recorder is not None and collect.recorder.recording))
        self.decide(save=True)
        self.assertTrue(self.spin(until=lambda: not collect.series.active))
        episodes = episode_dirs(self.tmp_raw())
        self.assertEqual(len(episodes), 2)
        for number, path in enumerate(episodes, start=1):
            meta = read_episode(path)
            self.assertEqual(meta['replay'], {'of': 'episode_000000', 'repetition': number, 'speed': 1.0})
            self.assertIsNone(meta['source'])                              # a replay is not itself replayable
            self.assertGreater(meta['summary']['frames'], 20)

    def test_a_discarded_repetition_is_done_again(self):
        window, collect = self.window, self.window.collect
        window.arm_runner = StubRunner(window.address, [('settle', 0.3), ('play', 0.4), ('finish', 0.3)])
        collect.series.begin('episode_000000', Path('/x/drive.jsonl'), (10.0, 12.0), 1, 1.0)
        self.decide(save=False)
        self.assertTrue(self.spin(until=lambda: collect.series.state == 'wait'))
        self.assertEqual(collect.series.saved, 0)
        collect.toggle()
        self.decide(save=True)
        self.assertTrue(self.spin(until=lambda: not collect.series.active))
        self.assertEqual(len(episode_dirs(self.tmp_raw())), 1)

    def test_a_replay_that_dies_midway_is_discarded_and_ends_the_series(self):
        window, collect = self.window, self.window.collect
        window.arm_runner = StubRunner(window.address, [('settle', 0.3), ('play', 0.3)])     # no 'finish'
        collect.series.begin('episode_000000', Path('/x/drive.jsonl'), (10.0, 12.0), 3, 1.0)
        self.assertTrue(self.spin(until=lambda: not collect.series.active))
        self.assertEqual(len(episode_dirs(self.tmp_raw())), 0)
        self.assertIsNone(collect.recorder)
        self.assertEqual(len(window.arm_runner.commands), 1)

    def test_a_replay_that_never_starts_ends_the_series(self):
        window, collect = self.window, self.window.collect
        window.arm_runner = StubRunner(window.address, [])
        collect.series.begin('episode_000000', Path('/x/drive.jsonl'), (10.0, 12.0), 3, 1.0)
        self.assertTrue(self.spin(until=lambda: not collect.series.active))
        self.assertEqual(len(episode_dirs(self.tmp_raw())), 0)

    def test_which_episodes_can_be_replayed(self):
        from teleop_gui import replay
        raw = Path(self.tmp.name)/'raw/x'
        for number, meta in enumerate([{'summary': {}, 'source': None}, {'summary': {}, 'replay': {'of': 'a'}},
                                       {'summary': {}, 'source': {'trace': 'no-such.jsonl', 'time_s': [1.0, 2.0]}}]):
            path = raw/f'episode_{number:06d}'
            path.mkdir(parents=True)
            (path/'episode.json').write_text(json.dumps(meta), encoding='utf-8')
            with self.assertRaises(ValueError) as raised:
                replay.replay_source(path)
            print(raised.exception) if False else None
        with self.assertRaises(ValueError):
            replay.replay_source(raw/'episode_missing')

    def tmp_raw(self):
        return Path(self.tmp.name)/'raw/replay_test'


class GuiActionsTest(unittest.TestCase):
    def test_teleop_commands_publish_state_and_scripts_exist(self):
        from teleop_gui import actions
        for action in actions.ACTIONS:
            command = actions.command(action, '127.0.0.1:47300')
            self.assertTrue((ROOT/command[1]).exists(), command)
            self.assertNotIn('{state}', command)
        real = actions.command(actions.find('开始遥操'), '127.0.0.1:47300')
        self.assertEqual(real[2:], ['--source', 'pico', '--enable-motion', '--publish-state', '127.0.0.1:47300'])
        self.assertIn('--no-gripper', actions.command(actions.find('开始遥操（不连夹爪）'), 'x:1'))
        # 模式: impedance is the script default (nothing added); position adds --servo-mode position to teleop and go-home.
        position = actions.command(actions.find('开始遥操'), 'x:1', 'position')
        self.assertEqual(position[2:], ['--source', 'pico', '--enable-motion', '--servo-mode', 'position', '--publish-state', 'x:1'])
        self.assertEqual(actions.command(actions.find('左臂 A 回起始姿态'), 'x:1'), ['bash', 'scripts/go_home.sh', '--arm', 'A'])
        self.assertEqual(actions.command(actions.find('左臂 A 回起始姿态'), 'x:1', 'position'),
                         ['bash', 'scripts/go_home.sh', '--arm', 'A', '--servo-mode', 'position'])
        self.assertEqual(actions.command(actions.find('安全下伺服（两臂）'), 'x:1'), ['bash', 'scripts/servo_off.sh', '--arm', 'both'])
        self.assertFalse(any(a.moves for a in actions.SAFE))
        self.assertFalse(any(a.script == 'load_ident.sh' for a in actions.ACTIONS))
        # Brake release always asks first and names the arm; hold needs no question.
        for arm, text in (('A', '左臂 A'), ('B', '右臂 B')):
            release = actions.find(f'松闸 {text}')
            self.assertEqual(actions.command(release, 'x:1'), ['bash', 'scripts/brake.sh', 'release', '--arm', arm])
            self.assertTrue(release.moves and text in release.confirm)
            self.assertEqual(actions.command(actions.find(f'抱闸 {text}'), 'x:1'), ['bash', 'scripts/brake.sh', 'hold', '--arm', arm])
            self.assertEqual(actions.find(f'抱闸 {text}').confirm, '')

class GuiTest(unittest.TestCase):
    """The real window (offscreen Qt), demo mode: cameras, teleop state, one episode, the status texts."""

    def exposure_sliders(self, window, spin):
        panel = window.camera_card.exposure
        row = panel.rows['cam_left_wrist']
        camera = window.camera_card.cameras['cam_left_wrist']
        self.assertTrue(row['auto'].isChecked())                       # starts on the camera's own auto exposure
        self.assertFalse(row['exposure'].isEnabled())                  # sliders only when auto is off
        row['auto'].setChecked(False)
        row['exposure'].setValue(60)
        row['gain'].setValue(10)
        self.assertEqual(camera.controls, {'auto': False, 'exposure': 60, 'gain': 10})
        self.assertEqual(camera.control_info()['exposure'][3], 60)
        row['exposure'].stepper[1].click()
        self.assertEqual(row['exposure'].value(), 110)
        self.assertEqual(camera.controls['exposure'], 110)
        row['exposure'].stepper[0].click()
        self.assertEqual(row['exposure'].value(), 60)
        panel.save()                                                   # demo mode: kept in memory, no file written
        self.assertEqual(window.settings['cameras']['cam_left_wrist']['controls'], {'auto': False, 'exposure': 60, 'gain': 10})
        self.assertEqual(window.settings['cameras']['cam_high'].get('controls'), {'auto': True})
        panel.all_auto()
        self.assertEqual(camera.controls['auto'], True)
        right = window.camera_card.cameras['cam_right_wrist']          # a D405 whose firmware refuses gain writes
        right.unsupported.add('gain')
        panel.opened()
        rrow = panel.rows['cam_right_wrist']
        rrow['auto'].setChecked(False)
        self.assertTrue(rrow['exposure'].isEnabled())
        self.assertFalse(rrow['gain'].isEnabled())
        self.assertFalse(any(b.isEnabled() for b in rrow['gain'].stepper))
        rrow['exposure'].setValue(70)
        self.assertEqual(panel.current()['cam_right_wrist'], {'auto': False, 'exposure': 70})
        panel.all_auto()
        spin(0.1)

    def test_demo_window_records_an_episode(self):
        try:
            from PySide6.QtWidgets import QApplication
        except ImportError:
            self.skipTest('PySide6 missing')
        os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')
        for key in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR'):
            os.environ.pop(key, None)
        from data_collect import settings as cs
        from teleop_gui.app import MainWindow
        app = QApplication.instance() or QApplication([])
        with tempfile.TemporaryDirectory() as root:
            config = cs.load()
            config['dataset'].update(root=root, name='gui_test', auto_convert=False)
            config['state_stream']['address'] = f'127.0.0.1:{free_port()}'
            window = MainWindow(config, demo=True)
            window.dataset_card.auto.setChecked(False)

            def spin(seconds):
                end = time.monotonic()+seconds
                while time.monotonic() < end:
                    app.processEvents()
                    time.sleep(0.01)
            try:
                spin(0.5)
                self.assertEqual(window.record_card.big.text(), '未就绪')
                self.assertFalse(window.record_card.start_button.isEnabled())
                window.camera_card.detect()
                window.camera_card.open_cameras()
                spin(0.8)
                self.assertEqual(window.record_card.big.text(), '就绪')
                self.assertEqual(window.teleop_card.stream.text()[:2], '模拟')
                self.exposure_sliders(window, spin)
                window.collect.start()
                spin(1.0)
                self.assertIn('录制中', window.record_card.big.text())
                self.assertFalse(window.camera_card.open_button.isEnabled())   # cameras stay open while recording
                window.collect.save()                                              # not while recording
                window.collect.discard()
                self.assertTrue(window.collect.recorder.recording)
                window.collect.toggle()                                            # Space: pause, then ask
                spin(0.3)
                self.assertFalse(window.collect.recorder.recording)
                self.assertIsNotNone(window.collect.dialog)
                self.assertIn('已停止', window.record_card.big.text())
                self.assertTrue(window.record_card.save_button.isEnabled())
                self.assertEqual(window.table.table.rowCount(), 0)                 # nothing written before the answer
                window.collect.dialog.reject()                                     # 稍后决定: still undecided
                spin(0.2)
                self.assertIsNone(window.collect.dialog)
                self.assertTrue(window.collect.busy())
                window.collect.save()
                spin(0.3)
                self.assertEqual(window.table.table.rowCount(), 1)
                self.assertEqual(window.table.table.item(0, 5).text(), '待转换')
                self.assertIn('episode_000001', window.record_card.detail.text())
                window.toggle_table()                                              # hide the list: nothing else changes
                self.assertTrue(window.table_card.isHidden())
                self.assertIn('展开', window.table_toggle.text())
                self.assertIn('1 段', window.table_toggle.text())
                self.assertEqual(window.table.table.rowCount(), 1)
                window.toggle_table()
                self.assertFalse(window.table_card.isHidden())
                window.teleop_card.run(actions_by_label('右臂 B 回起始姿态'))
                spin(0.1)
                self.assertFalse(window.arm_runner.running)                       # demo never runs a moving script
            finally:
                window.close()


def actions_by_label(label):
    from teleop_gui import actions
    return next(a for a in actions.ACTIONS if a.label == label)

if __name__ == '__main__':
    unittest.main()
