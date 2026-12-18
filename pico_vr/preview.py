# 【文件作用】PICO/VR 预览入口。VR 配置与旧机械臂的参考模型配置分开读取。
# reference_* 只用于离线参考预览，不代表新机械臂的模型或参数。
"""Run PICO (or replayed) input through the offline preview. Writes a trace file; never drives the robot.

  python -m pico_vr.preview --source fake --scenario normal
  python -m pico_vr.preview --source pico --side right --seconds 30   # reads PICO only
"""
import argparse
import json
import math
from pathlib import Path
import time

from offline_preview.control import ControllerFrame
from offline_preview.model import NeroModel, load_config
from offline_preview.scenarios import SCENARIOS, records

from .controller import PicoPreviewController
from .xr_source import open_pico_source

ROOT = Path(__file__).resolve().parents[1]


def load_pico_config(path=None):
    """PICO input settings only; no robot model, joint home or driver settings."""
    return json.loads(Path(path or ROOT/'config/pico.json').read_text())


def load_reference_preview_config(path=None):
    """Combine VR input settings with legacy tuning for the offline reference only."""
    reference = json.loads(Path(path or ROOT/'config/reference_preview.json').read_text())
    if reference.get('preview_only') is not True:
        raise ValueError('Legacy tuning must be marked preview_only')
    return {**reference, **load_pico_config()}


def load_robot_config(pico_config=None):
    """Legacy NERO reference model. Replace this layer when the new arm is known."""
    config = load_config()
    home = (pico_config if pico_config is not None else load_reference_preview_config()).get('home_deg')
    if home is not None:
        config['simulation_home_deg'] = home
    return config


def fake_inputs(name):
    for record in records(name):
        yield record['time_s'], ControllerFrame(**record['controller']), record['headset_pose_xyzw']


def pico_inputs(side, seconds, rate_hz, stale_timeout_s):
    source = open_pico_source(side, stale_timeout_s)
    try:
        start = time.monotonic()
        while time.monotonic()-start < seconds:
            frame, headset = source.poll()
            yield time.monotonic(), frame, headset
            time.sleep(1/rate_hz)
    finally:
        source.close()


def run(inputs, out_path, config=None, pico_config=None):
    pico_config = pico_config or load_reference_preview_config()
    config = config or load_robot_config(pico_config)
    controller = PicoPreviewController(NeroModel(config), config, pico_config)
    states, last = {}, None
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open('w') as trace:
        for now, frame, headset in inputs:
            last = controller.step(frame, headset, now)
            states[last['state']] = states.get(last['state'], 0)+1
            trace.write(json.dumps({'time_s': now, **last})+'\n')
    if last is None:
        raise ValueError('No input frames received; increase --seconds or check the input source')
    return {'states': states, 'final': last}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--source', choices=['fake', 'pico'], default='fake')
    parser.add_argument('--scenario', choices=sorted(SCENARIOS), default='normal')
    parser.add_argument('--side', choices=['left', 'right'])
    parser.add_argument('--seconds', type=float, default=30.0)
    args = parser.parse_args()
    if args.seconds <= 0 or not math.isfinite(args.seconds):
        parser.error('--seconds must be a finite positive number')
    pico_config = load_reference_preview_config()
    print('PICO/VR 预览：使用旧 NERO 离线参考模型，新机械臂尚未配置；硬件指令发送数为 0。')
    if args.source == 'fake':
        inputs, name = fake_inputs(args.scenario), args.scenario
    else:
        inputs, name = pico_inputs(args.side or pico_config['side'], args.seconds, pico_config['rate_hz'],
                                pico_config['stale_timeout_s']), 'pico'
    out_path = ROOT/'artifacts/pico'/f'{name}-trace.jsonl'
    try:
        result = run(inputs, out_path, pico_config=pico_config)
    except KeyboardInterrupt:
        return
    print(f"状态帧数: {result['states']}\n最终原因: {result['final']['reason']}\n"
          f"硬件指令发送数: {result['final']['hardware_commands_sent']}\n轨迹: {out_path}")


if __name__ == '__main__':
    main()
