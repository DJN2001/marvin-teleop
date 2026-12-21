"""Intel RealSense (D405) colour stream via pyrealsense2 (built from third_party/librealsense, RSUSB backend).

Same settings as LeRobot's RealSenseCamera: colour only (no depth), RGB8, the configured width/height/fps.
"""
from .base import Camera, CameraError


def _rs():
    try:
        import pyrealsense2 as rs
    except ImportError as error:
        raise CameraError('缺少 pyrealsense2：在 nero_vr 环境里安装（third_party/librealsense 编译，或 pip install pyrealsense2）') from error
    return rs


def list_devices():
    """[{'type': 'realsense', 'serial', 'name'}] of the connected RealSense cameras; [] when the library is missing."""
    try:
        rs = _rs()
    except CameraError:
        return []
    out = []
    for device in rs.context().query_devices():
        out.append({'type': 'realsense', 'serial': device.get_info(rs.camera_info.serial_number),
                    'name': device.get_info(rs.camera_info.name)})
    return out


class RealSenseCamera(Camera):
    kind = 'realsense'

    def _open(self):
        rs = _rs()
        if not self.serial:
            raise CameraError(f'{self.name}：没有绑定序列号（GUI「识别相机」）')
        self.rs = rs
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(str(self.serial))
        config.enable_stream(rs.stream.color, self.width, self.height, rs.format.rgb8, self.fps)
        profile = self.pipeline.start(config)
        device = profile.get_device()
        self.sensor = self._find_sensor(rs, device)
        # D405 gain cannot be used while streaming: every write, and later even the read, fails with
        # RS2_USB_STATUS_PIPE (firmware 5.15.1.55, RSUSB backend; checked 2026-12-21 on both cameras).
        # Exposure works, so only exposure is offered.
        self.unsupported.add('gain')

    @staticmethod
    def _find_sensor(rs, device):
        """The sensor that makes the colour stream and has exposure. The D405 has no separate 'RGB Camera': its
        colour comes from the 'Stereo Module', so look at the streams, not at the name."""
        candidates = [s for s in device.query_sensors() if s.supports(rs.option.exposure)]
        for sensor in candidates:
            if any(p.stream_type() == rs.stream.color for p in sensor.get_stream_profiles()):
                return sensor
        for sensor in candidates:
            if sensor.get_info(rs.camera_info.name) == 'RGB Camera':
                return sensor
        return candidates[0] if candidates else None

    def _range(self, option):
        r = self.sensor.get_option_range(option)
        return (r.min, r.max, r.step, self.sensor.get_option(option))

    def _control_info(self):
        if self.sensor is None:
            return {}
        rs = self.rs
        info = {'auto': bool(self.sensor.get_option(rs.option.enable_auto_exposure)),
                'exposure': self._range(rs.option.exposure)}
        if 'gain' not in self.unsupported:
            info['gain'] = self._range(rs.option.gain)
        return info

    def _set(self, option, value):
        """One option write; the error says which option and value the camera refused."""
        try:
            self.sensor.set_option(option, float(value))
        except RuntimeError as error:
            raise CameraError(f'{option} = {value} 被相机拒绝：{error}') from error

    def _apply_controls(self):
        """Units are the library's: exposure in 100 us, gain unitless."""
        if self.sensor is None:
            raise CameraError(f'{self.name}：找不到彩色传感器')
        rs, c = self.rs, self.controls
        if 'auto' in c:
            self._set(rs.option.enable_auto_exposure, 1 if c['auto'] else 0)
        if not c.get('auto', False):
            if 'exposure' in c:
                self._set(rs.option.exposure, c['exposure'])

    def _grab(self):
        try:
            frames = self.pipeline.wait_for_frames(1000)
        except RuntimeError:
            return None                                  # timeout; the thread tries again
        color = frames.get_color_frame()
        if not color:
            return None
        import numpy as np
        return np.asanyarray(color.get_data()).copy()

    def _close(self):
        if getattr(self, 'pipeline', None) is not None:
            self.pipeline.stop()
            self.pipeline = None
        self.sensor = None
