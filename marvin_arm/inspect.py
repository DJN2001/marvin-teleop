"""Inspect the Marvin model and optionally the SDK files; cross-check FK with the SDK libKine. Does not connect."""
import argparse
import importlib.util
import json

import numpy as np

from .model import MarvinModel
from .sdk import ROOT, load_profile, load_sdk, sdk_paths

KINE_CONFIG = 'CommonConfig/ccs_m6_40.MvKDCfg'


def libkine_check(model, poses=13, seed=0):
    """Largest flange position (m) and rotation (rad) difference to the SDK's libKine, offline."""
    directory = sdk_paths(model.profile)[0].parent
    spec = importlib.util.spec_from_file_location('marvin_fx_kine', directory/'fx_kine.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    kine = module.Marvin_Kine()
    kine.log_switch(0)
    arm = 'AB'.index(model.profile['arm'])
    config = kine.load_config(arm_type=arm, config_path=str(directory/KINE_CONFIG))
    pick = lambda key: config[key][arm if len(config[key]) > arm else 0]
    kine.initial_kine(robot_type=pick('TYPE'), dh=pick('DH'), pnva=pick('PNVA'), j67=pick('BD'))
    rng = np.random.default_rng(seed)
    worst_position = worst_rotation = 0.0
    for index in range(poses):
        q = np.zeros(model.dof) if index == 0 else rng.uniform(model.lower, model.upper)*0.6
        reference = np.asarray(kine.fk(joints=np.rad2deg(q).tolist()), dtype=float)
        pose = model.fk(q)
        worst_position = max(worst_position, float(np.linalg.norm(reference[:3, 3]/1000-pose.position)))
        cosine = (np.trace(reference[:3, :3].T @ pose.rotation)-1)/2
        worst_rotation = max(worst_rotation, float(np.arccos(np.clip(cosine, -1, 1))))
    return {'poses': poses, 'max_position_m': worst_position, 'max_rotation_rad': worst_rotation}


def inspect_assets():
    profile = load_profile()
    model = MarvinModel(profile, require_home=False)
    return {'model': profile['model'], 'arm': profile['arm'], 'dof': model.dof,
            'home_flange_m': None if model.home is None else model.fk(model.home).position.tolist(),
            'reach_limit_geometry': model.reach is not None,
            'farthest_shoulder_to_wrist_m': None if model.reach is None else model.reach[2],
            'hardware_commands_sent': 0}, model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-sdk', action='store_true',
                        help='load the SDK (checks SHA-256) and compare FK with libKine, without connecting')
    args = parser.parse_args()
    result, model = inspect_assets()
    if args.check_sdk:
        load_sdk()
        result['sdk_load'] = 'ok'
        result['sdk_files'] = [str(path.relative_to(ROOT)) for path in sdk_paths()]
        result['libkine_fk_check'] = libkine_check(model)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
