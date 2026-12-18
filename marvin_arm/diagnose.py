"""Read-only controller diagnosis; never enables, clears errors or changes modes or parameters.

Connects, checks identity, compares config/marvin.json with the DH table and joint limits stored on
the controller (the same check MarvinRobot.enable() runs), and prints the arm state, error codes and
current joints (so they can be copied into robot_pose.home_deg). Only parameter reads and the
subscription are used: no clear_set/send_cmd, so no command frame is sent.
"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import time
from zoneinfo import ZoneInfo
import numpy as np

from .model import MarvinModel
from .robot import MarvinRobot, close_shielded, compare_with_controller, describe_state


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stream-seconds', type=float, default=0,
                        help='also poll joint feedback for this duration, without changing mode')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.stream_seconds) or not 0 <= args.stream_seconds <= 10:
        parser.error('--stream-seconds must be in [0, 10]')
    model = MarvinModel(require_home=False)
    robot = MarvinRobot(model)
    try:
        q = robot.connect()
        backend = robot.backend
        info = robot.info
        result = {'read_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
                  'connection': model.profile['connection'], 'robot_info': info,
                  'state_text': describe_state(info['state'], info['error']),
                  'servo_errors': backend.servo_errors(),
                  'q_deg': np.rad2deg(q).tolist(), 'home_deg': model.profile['home_deg'],
                  'model_flange_m': model.fk(q).position.tolist(),
                  'model_check': compare_with_controller(model, backend.controller_model()),
                  'hardware_commands_sent': robot.commands_sent}
        if args.stream_seconds:
            deadline, samples = time.monotonic()+args.stream_seconds, 0
            while time.monotonic() < deadline:
                q = robot.read_joints()
                samples += 1
                time.sleep(.02)
            result['feedback_stream'] = {'samples': samples, 'final_q_deg': np.rad2deg(q).tolist()}
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        print(json.dumps(result, ensure_ascii=False, indent=2))
    finally:
        errors = close_shielded(robot)
        if errors:
            raise RuntimeError(f'Connection cleanup errors: {errors}')


if __name__ == '__main__':
    main()
