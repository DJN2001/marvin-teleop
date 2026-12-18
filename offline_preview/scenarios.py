"""Deterministic simulated controller/headset records, sampled at 50 Hz."""
import math

from scipy.spatial.transform import Rotation


SCENARIOS = {
    'normal': '平移与转动',
    'reclutch': '松手与重新握持',
    'tracking_loss': '追踪丢失后恢复',
    'disconnect': '无线断连后恢复',
    'stale': '数据停止更新',
    'jump': '手柄位置突跳',
    'workspace': '目标超出范围',
    'invalid': '无效姿态数据',
    'head_only': '只移动头显',
}


def records(name, duration=6.0, dt=0.02):
    if name not in SCENARIOS:
        raise ValueError(f'Unknown scenario: {name}')
    for i in range(round(duration/dt)+1):
        t = round(i*dt, 8)
        progress = max(0.0, min(1.0, (t-0.5)/3))
        smooth = 0.5-0.5*math.cos(math.pi*progress)
        position = [0.035*smooth, 0.035*smooth, -0.08*smooth]
        rotation = Rotation.from_euler('y', 0.3*smooth).as_quat().tolist()
        grip = 0.0 if t < 0.5 or t >= 5.5 else 1.0
        frame = dict(stamp_ns=1_000_000_000+round(t*1e9), received_at_s=t,
                     position=position, quaternion_xyzw=rotation,
                     grip=grip, trigger=0.5*(1-math.cos(t)), tracking_valid=True, connected=True)
        if name == 'reclutch':
            if 2 <= t < 3:
                frame['grip'] = 0.0
            if t >= 2:
                frame['position'] = [position[0]+0.25, position[1], position[2]]
        elif name in ('tracking_loss','disconnect'):
            if 2 <= t < 2.6:
                frame['tracking_valid' if name == 'tracking_loss' else 'connected'] = False
            if 3.2 <= t < 3.5:
                frame['grip'] = 0.0
        elif name == 'stale':
            if 2 <= t < 2.8:
                # Keep an advancing local receipt time to exercise cached source data.
                frame['stamp_ns'] = 1_000_000_000+round(1.98*1e9)
            if 3.2 <= t < 3.5:
                frame['grip'] = 0.0
        elif name == 'jump' and t >= 2:
            frame['position'] = [position[0]+0.5, position[1], position[2]]
        elif name == 'workspace':
            frame['position'] = [0.0, 0.0, -0.12*max(0,t-0.5)]
            frame['quaternion_xyzw'] = [0,0,0,1]
        elif name == 'invalid' and 2 <= t < 2.5:
            frame['quaternion_xyzw'] = [0,0,0,0]
        elif name == 'head_only':
            frame['position'], frame['quaternion_xyzw'] = [0,0,0], [0,0,0,1]
        # Head movement is recorded for future adapters, but never controls this arm.
        yield {'time_s': t, 'controller': frame,
               'headset_pose_xyzw': [0.2*math.sin(t),1.6,0,0,0,0,1]}
