"""LZ 两指夹爪 Python SDK (RS485)。

    from lzgripper import Bus, Gripper

    with Bus("COM5", 115200) as bus:
        g = Gripper(bus, addr=1, open_deg=0, close_deg=-300)
        g.open()
        r = g.grip(current_A=0.8)
        print(r.gripped, r.opening)
"""
from . import protocol
from .bus import Bus
from .errors import LZError, NoResponse, BadReply, DeviceFault, NotConfigured
from .gripper import Gripper, GripResult
from .motor import Motor, Status, MotionParams
from .protocol import MitLimits, BAUDRATES

__version__ = "1.0.0"
__all__ = ["Bus", "Motor", "Gripper", "GripResult", "Status", "MotionParams", "MitLimits", "BAUDRATES",
           "LZError", "NoResponse", "BadReply", "DeviceFault", "NotConfigured", "protocol"]
