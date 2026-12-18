# 从预览入口复制并调整：只记录 PICO/VR 输入，不创建机械臂模型。
"""Record controller/headset input as replayable JSONL, without robot kinematics or output."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

from offline_preview.scenarios import SCENARIOS
from .preview import ROOT, fake_inputs, load_pico_config, pico_inputs


def record(inputs, output):
    """Store the original timestamp, pose, buttons and headset pose for each frame."""
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    try:
        with output.open('w', encoding='utf-8') as stream:
            for now, frame, headset in inputs:
                row = {'time_s': now, 'controller': None if frame is None else asdict(frame),
                       'headset_pose_xyzw': headset}
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                count += 1
    finally:
        close = getattr(inputs, 'close', None)
        if close is not None:
            close()
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', choices=['fake', 'pico'], default='fake')
    parser.add_argument('--scenario', choices=sorted(SCENARIOS), default='normal')
    parser.add_argument('--side', choices=['left', 'right'])
    parser.add_argument('--seconds', type=float, default=30.0)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.seconds <= 0 or not math.isfinite(args.seconds):
        parser.error('--seconds must be a finite positive number')
    config = load_pico_config()
    if args.source == 'fake':
        inputs = fake_inputs(args.scenario)
    else:
        inputs = pico_inputs(args.side or config['side'], args.seconds, config['rate_hz'], config['stale_timeout_s'])
    output = args.output or ROOT/'artifacts/vr'/f'{args.source}-{time.time_ns()}-input.jsonl'
    try:
        count = record(inputs, output)
    except KeyboardInterrupt:
        print(f'已停止记录，已写入的数据保留在 {output}')
        return
    print(f'已记录 {count} 帧 PICO/VR 输入；硬件指令发送数: 0\n输入记录: {output}')


if __name__ == '__main__':
    main()
