# 【文件作用】纯计算：头显偏航参考系换算，以及手柄位姿的滤波与有效性检查。
# 不涉及网络、CAN 或机械臂。
"""Pure computation: headset-yaw reference frame and light pose filtering for PICO controller poses."""
import numpy as np
from scipy.spatial.transform import Rotation

FORWARD = np.array([0.0, 0.0, -1.0])  # PICO world: +X right, +Y up, -Z forward


def valid_pose(pose, min_norm=0.95, max_norm=1.05):
    """Return (position, unit quaternion xyzw) for a finite 7-vector pose, else None."""
    try:
        pose = np.asarray(pose, dtype=float)
    except (TypeError, ValueError):
        return None
    if pose.shape != (7,) or not np.all(np.isfinite(pose)):
        return None
    norm = np.linalg.norm(pose[3:])
    if not min_norm <= norm <= max_norm:
        return None
    return pose[:3].copy(), pose[3:]/norm


def headset_yaw_rotation(headset_pose, min_horizontal=0.2):
    """Rotation about world +Y that takes -Z to the headset's horizontal gaze direction.

    Pitch and roll are discarded on purpose. Returns (matrix, yaw_rad), or None when the pose is
    invalid or the headset looks nearly straight up/down (yaw undefined).
    """
    parsed = valid_pose(headset_pose)
    if parsed is None:
        return None
    forward = Rotation.from_quat(parsed[1]).apply(FORWARD)
    horizontal = np.array([forward[0], forward[2]])
    length = np.linalg.norm(horizontal)
    if length < min_horizontal:
        return None
    yaw = float(np.arctan2(-horizontal[0], -horizontal[1]))
    return Rotation.from_euler('y', yaw).as_matrix(), yaw


class PoseFilter:
    """EMA on position and rotation-vector EMA on orientation; alpha 1 passes data through."""

    def __init__(self, position_alpha, orientation_alpha):
        for alpha in (position_alpha, orientation_alpha):
            if not 0 < alpha <= 1:
                raise ValueError('filter alpha must be in (0, 1]')
        self.position_alpha, self.orientation_alpha = position_alpha, orientation_alpha
        self.reset()

    def reset(self):
        self.position = self.rotation = None

    def update(self, position, quaternion_xyzw):
        rotation = Rotation.from_quat(quaternion_xyzw)
        if self.position is None:
            self.position, self.rotation = np.asarray(position, dtype=float).copy(), rotation
        else:
            self.position = self.position+self.position_alpha*(position-self.position)
            step = (rotation*self.rotation.inv()).as_rotvec()
            self.rotation = Rotation.from_rotvec(step*self.orientation_alpha)*self.rotation
        return self.position.copy(), self.rotation.as_quat()
