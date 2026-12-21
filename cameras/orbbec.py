"""Orbbec (Gemini 335) colour stream via pyorbbecsdk (pip pyorbbecsdk2 in nero_vr; C++ SDK in third_party/OrbbecSDK_v2).

Colour only. Asks for RGB at the configured size/fps; if the camera only offers MJPG/YUYV at that size the SDK's
FormatConvertFilter turns it into RGB. Needs the Orbbec udev rules (otherwise "openUsbDevice failed").
"""
from pathlib import Path

import numpy as np

from .base import Camera, CameraError


def _ob():
    try:
        import pyorbbecsdk as ob
    except ImportError as error:
        raise CameraError('缺少 pyorbbecsdk：在 nero_vr 环境里 pip install pyorbbecsdk2') from error
    return ob


_context = None


def _ctx(ob):
    global _context
    if _context is None:
        # The SDK writes ./Log in the working directory by default; keep it with the other run logs (not in git).
        log_dir = Path(__file__).resolve().parents[1]/'artifacts/orbbec'
        log_dir.mkdir(parents=True, exist_ok=True)
        try:
            ob.Context.set_logger_to_file(ob.OBLogLevel.WARNING, str(log_dir))
        except Exception:                                # noqa: BLE001
            pass
        _context = ob.Context()
        try:
            _context.set_logger_level(ob.OBLogLevel.ERROR)
        except Exception:                                # noqa: BLE001
            pass
    return _context


def list_devices():
    try:
        ob = _ob()
    except CameraError:
        return []
    out = []
    devices = _ctx(ob).query_devices()
    for i in range(devices.get_count()):
        try:
            out.append({'type': 'orbbec', 'serial': devices.get_device_serial_number_by_index(i),
                        'name': devices.get_device_name_by_index(i)})
        except Exception as error:                       # noqa: BLE001
            out.append({'type': 'orbbec', 'serial': None, 'name': f'Orbbec（读不到信息：{error}）'})
    return out


class OrbbecCamera(Camera):
    kind = 'orbbec'

    def _open(self):
        ob = _ob()
        self.ob = ob
        devices = _ctx(ob).query_devices()
        if devices.get_count() == 0:
            raise CameraError(f'{self.name}：没有找到 Orbbec 相机')
        try:
            device = devices.get_device_by_serial_number(str(self.serial)) if self.serial else devices.get_device_by_index(0)
        except Exception as error:                       # noqa: BLE001
            raise CameraError(f'{self.name}：打不开 Orbbec {self.serial or ""}：{error}'
                              + ('；多半是没装 udev 规则（见 README「相机」）' if 'openUsbDevice' in str(error) else '')) from error
        self.device = device
        self.pipeline = ob.Pipeline(device)
        profiles = self.pipeline.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
        profile = None
        for fmt in (ob.OBFormat.RGB, ob.OBFormat.MJPG, ob.OBFormat.YUYV, ob.OBFormat.UNKNOWN_FORMAT):
            try:
                profile = profiles.get_video_stream_profile(self.width, self.height, fmt, self.fps)
                break
            except Exception:                            # noqa: BLE001
                continue
        if profile is None:
            raise CameraError(f'{self.name}：Gemini 没有 {self.width}x{self.height}@{self.fps} 的彩色流')
        config = ob.Config()
        config.enable_stream(profile)
        self.converter = None
        if profile.get_format() != ob.OBFormat.RGB:
            conversions = {ob.OBFormat.MJPG: ob.OBConvertFormat.MJPG_TO_RGB888,
                           ob.OBFormat.YUYV: ob.OBConvertFormat.YUYV_TO_RGB888}
            if profile.get_format() not in conversions:
                raise CameraError(f'{self.name}：彩色格式 {profile.get_format()} 不支持')
            self.converter = ob.FormatConvertFilter()
            self.converter.set_format_convert_format(conversions[profile.get_format()])
        self.pipeline.start(config)

    def _prop(self, name):
        return getattr(self.ob.OBPropertyID, name)

    def _range(self, name):
        r = self.device.get_int_property_range(self._prop(name))
        return (r.min, r.max, r.step, self.device.get_int_property(self._prop(name)))

    def _control_info(self):
        return {'auto': bool(self.device.get_bool_property(self._prop('OB_PROP_COLOR_AUTO_EXPOSURE_BOOL'))),
                'exposure': self._range('OB_PROP_COLOR_EXPOSURE_INT'), 'gain': self._range('OB_PROP_COLOR_GAIN_INT')}

    def _apply_controls(self):
        c = self.controls
        if 'auto' in c:
            self.device.set_bool_property(self._prop('OB_PROP_COLOR_AUTO_EXPOSURE_BOOL'), bool(c['auto']))
        if not c.get('auto', False):
            if 'exposure' in c:
                self.device.set_int_property(self._prop('OB_PROP_COLOR_EXPOSURE_INT'), int(c['exposure']))
            if 'gain' in c:
                self.device.set_int_property(self._prop('OB_PROP_COLOR_GAIN_INT'), int(c['gain']))

    def _grab(self):
        frames = self.pipeline.wait_for_frames(1000)
        if frames is None:
            return None
        color = frames.get_color_frame()
        if color is None:
            return None
        if self.converter is not None:
            color = self.converter.process(color)
            if color is None:
                return None
            color = color.as_video_frame()
        data = np.asarray(color.get_data(), dtype=np.uint8)
        return data.reshape(color.get_height(), color.get_width(), 3).copy()

    def _close(self):
        if getattr(self, 'pipeline', None) is not None:
            self.pipeline.stop()
            self.pipeline = None
