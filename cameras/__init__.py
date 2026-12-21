"""Cameras for data collection: two RealSense D405 and one Orbbec Gemini 335 (plus a fake one for demos/tests)."""
from .base import Camera, CameraError


def make_camera(name, spec, serial=None):
    """spec: one entry of config/collect.yaml cameras (type, width, height, fps)."""
    kind = spec['type']
    args = dict(name=name, width=spec.get('width', 640), height=spec.get('height', 480), fps=spec.get('fps', 30),
                serial=serial or spec.get('serial'), controls=spec.get('controls'))
    if kind == 'realsense':
        from .realsense import RealSenseCamera
        return RealSenseCamera(**args)
    if kind == 'orbbec':
        from .orbbec import OrbbecCamera
        return OrbbecCamera(**args)
    if kind == 'fake':
        from .fake import FakeCamera
        return FakeCamera(**args)
    raise CameraError(f'{name}：不认识的相机类型 {kind!r}（realsense / orbbec / fake）')


def list_devices():
    """Connected cameras of both kinds: [{'type', 'serial', 'name'}]. Missing libraries just give no entries."""
    from . import orbbec, realsense
    found = []
    for module in (realsense, orbbec):
        try:
            found += module.list_devices()
        except Exception as error:                       # noqa: BLE001
            found.append({'type': module.__name__.rsplit('.', 1)[-1], 'serial': None, 'name': f'枚举失败：{error}'})
    return found


__all__ = ['Camera', 'CameraError', 'make_camera', 'list_devices']
