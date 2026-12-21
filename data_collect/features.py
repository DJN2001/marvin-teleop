"""What one recorded frame holds, shared by the recorder (nero_vr, Python 3.10) and the converter (lerobot env, 3.12).

Layout (LeRobot bimanual convention, left arm first, as in the ALOHA datasets):
  observation.state = [left J1..J7 measured (deg), left gripper (0 open / 1 closed),
                       right J1..J7 measured (deg), right gripper]          16 x float32
  action            = [left J1..J7 commanded (deg), left gripper command,
                       right J1..J7 commanded (deg), right gripper command]  16 x float32
  observation.images.<camera> = RGB uint8 (H, W, 3), stored as video.
Left = arm A (left PICO controller), right = arm B. The commanded joints are what the teleop loop sent to the
joint-impedance controller in that cycle, so a policy trained on this outputs joint targets for the same controller.
Gripper state = the last open/close command the gripper accepted; gripper action = what the operator asked for last.
Only numpy here: the converter imports this module in the lerobot environment.
"""
import numpy as np

ARMS = (('left', 'A'), ('right', 'B'))
JOINTS = 7
NAMES = [f'{side}_{part}.pos' for side, _ in ARMS for part in [f'j{i}' for i in range(1, JOINTS+1)] + ['gripper']]
DIM = len(NAMES)


class MissingData(ValueError):
    pass


def gripper_values(entry):
    """(state, action) of one gripper from the stream entry; None entry (no gripper) gives (0, 0)."""
    if not entry:
        return 0.0, 0.0
    commanded = 1.0 if entry.get('closed') else 0.0
    applied = entry.get('applied')
    state = 1.0 if applied == 'close' else 0.0 if applied == 'open' else commanded   # preview: nothing applied
    return state, commanded


def vectors(message):
    """(state, action, flags) from one state_stream message. Raises MissingData when an arm is missing.

    flags: state_from_command (no measured joints: offline preview), no_gripper (no gripper data for some arm).
    """
    arms = message.get('arms') or {}
    grippers = message.get('grippers') or {}
    state, action = [], []
    flags = {'state_from_command': False, 'no_gripper': False}
    for side, arm in ARMS:
        entry = arms.get(arm)
        if not entry or entry.get('cmd_deg') is None or len(entry['cmd_deg']) != JOINTS:
            raise MissingData(f'{"左" if arm == "A" else "右"}臂 {arm} 没有关节数据（遥操没在跑，或 runtime.teleop_left_arm 关了）')
        measured = entry.get('meas_deg')
        if measured is None or len(measured) != JOINTS:
            measured, flags['state_from_command'] = entry['cmd_deg'], True
        g_state, g_action = gripper_values(grippers.get(arm))
        if arm not in grippers:
            flags['no_gripper'] = True
        state += list(measured)+[g_state]
        action += list(entry['cmd_deg'])+[g_action]
    return np.asarray(state, dtype=np.float32), np.asarray(action, dtype=np.float32), flags


def dataset_features(cameras):
    """LeRobot features dict (same shape as lerobot.utils.feature_utils.hw_to_dataset_features gives).

    cameras: {name: (height, width)}.
    """
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (DIM,), 'names': list(NAMES)},
        'action': {'dtype': 'float32', 'shape': (DIM,), 'names': list(NAMES)},
    }
    for name, (height, width) in cameras.items():
        features[f'observation.images.{name}'] = {'dtype': 'video', 'shape': (int(height), int(width), 3),
                                                  'names': ['height', 'width', 'channels'],
                                                  'info': {'is_depth_map': False}}
    return features
