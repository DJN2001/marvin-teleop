class LZError(Exception):
    """SDK 所有异常的基类"""


class NoResponse(LZError):
    """设备无应答 (地址/波特率/接线错误, 或总线未打开)"""


class BadReply(LZError):
    """收到应答但内容无法解析"""


class DeviceFault(LZError):
    """设备上报故障"""

    def __init__(self, code, msg=None):
        from .protocol import fault_text
        self.code = code
        super().__init__(msg or fault_text(code))


class NotConfigured(LZError):
    """夹爪行程等参数未配置"""
