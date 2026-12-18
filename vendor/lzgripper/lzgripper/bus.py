"""RS485 总线: 串口管理与一问一答事务 (线程安全)。"""
import threading
import time

from . import protocol as P
from .errors import NoResponse, BadReply

# 重发不会造成额外动作的命令才允许自动重试 (相对运动/校准/重启等不在此列)
IDEMPOTENT = {P.Cmd.VERSION, P.Cmd.STATUS, P.Cmd.CLEAR_FAULT, P.Cmd.READ_USER, P.Cmd.READ_HW, P.Cmd.READ_MOTION,
              P.Cmd.WRITE_MOTION, P.Cmd.FILTER_PARAMS, P.Cmd.CURRENT, P.Cmd.SPEED, P.Cmd.ABS_POS, P.Cmd.HOME,
              P.Cmd.COMM_TIMEOUT, P.Cmd.BRAKE, P.Cmd.FREE, P.Cmd.MIT_LIMITS, P.Cmd.MIT_STATE, P.Cmd.MIT_CTRL}
_ABS_FLAG_CMDS = {P.Cmd.POS_SPEED, P.Cmd.TRAPEZOID, P.Cmd.POS_FILTER}   # data[0]==0 时为绝对位置, 可重试


def _retry_safe(c, data):
    return c in IDEMPOTENT or (c in _ABS_FLAG_CMDS and data[:1] == b"\0")


class Bus:
    """一条 RS485 总线 (一个串口), 可挂多台设备。

        with Bus("COM5") as bus:
            g = Gripper(bus, addr=1)

    ser: 可传入已打开的类 serial.Serial 对象 (测试或自定义传输), 此时忽略 port/baudrate。
    """

    def __init__(self, port=None, baudrate=115200, timeout=None, retries=1, ser=None):
        self.port, self.baudrate = port, baudrate
        self.timeout = timeout          # None = 按波特率自动估算
        self.retries = retries
        self.ser = ser
        self.seq = 0
        self.lock = threading.RLock()
        self.on_traffic = None          # 回调 (tx_bytes, Frame|None, raw_rx_bytes), 用于抓包/日志
        if ser is None and port is not None:
            self.open()

    # ---------- 生命周期 ----------
    def open(self):
        import serial
        if self.ser is None:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.005)
        return self

    def close(self):
        with self.lock:
            if self.ser is not None:
                self.ser.close()
                self.ser = None

    @property
    def is_open(self):
        return self.ser is not None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---------- 事务 ----------
    def _byte_time(self):
        return 10 / (getattr(self.ser, "baudrate", None) or self.baudrate or 115200)

    def transact(self, addr, c, data=b"", timeout=None):
        """发送一帧并等待匹配序号与命令码的应答 -> (tx_bytes, Frame 或 None, 收到的原始字节)。
        广播地址与不应答命令只发送不等待。不抛超时异常, 适合需要自行处理丢包的场合 (如 GUI)。"""
        with self.lock:
            if self.ser is None:
                raise NoResponse("总线未打开")
            self.seq = (self.seq + 1) & 0xFF
            tx = P.build(self.seq, addr, c, data)
            self.ser.reset_input_buffer()
            self.ser.write(tx)
            if addr == P.ADDR_BROADCAST or c in P.NO_REPLY:
                self._notify(tx, None, b"")
                return tx, None, b""
            if timeout is None:
                timeout = self.timeout
            if timeout is None:
                timeout = 0.08 + (len(tx) + 7 + 48) * self._byte_time()
            deadline = time.monotonic() + timeout
            buf = bytearray()
            rx_all = bytearray()
            while time.monotonic() < deadline:
                chunk = self.ser.read(self.ser.in_waiting or 1)
                if not chunk:
                    continue
                buf += chunk
                rx_all += chunk
                while True:
                    f, drop = P.extract(buf)
                    del buf[:drop]
                    if f is None:
                        break
                    if f.seq == self.seq and f.cmd == c:
                        self._notify(tx, f, bytes(rx_all))
                        return tx, f, bytes(rx_all)
            self._notify(tx, None, bytes(rx_all))
            return tx, None, bytes(rx_all)

    def _notify(self, tx, f, raw):
        if self.on_traffic:
            try:
                self.on_traffic(tx, f, raw)
            except Exception:  # noqa: BLE001  日志回调出错不影响通信
                pass

    def request(self, addr, c, data=b"", timeout=None, retries=None, mit_limits=None):
        """发送并解析应答 -> dict (广播/不应答命令返回 None)。无应答抛 NoResponse, 无法解析抛 BadReply。"""
        if retries is None:
            retries = self.retries
        if not _retry_safe(c, data):
            retries = 0
        for attempt in range(retries + 1):
            tx, f, raw = self.transact(addr, c, data, timeout)
            if addr == P.ADDR_BROADCAST or c in P.NO_REPLY:
                return None
            if f is not None:
                info = P.parse(f.cmd, f.data, mit_limits)
                if info is None:
                    raise BadReply(f"命令 0x{c:02X} 应答无法解析: {f.raw.hex(' ')}")
                return info
        raise NoResponse(f"地址 {addr} 命令 0x{c:02X} 无应答" + (f" (收到 {raw.hex(' ')})" if raw else ""))

    def scan(self, addrs=range(1, 255), timeout=0.03):
        """逐个地址读版本, 返回应答的地址列表。"""
        found = []
        for a in addrs:
            try:
                self.request(a, *P.read_version(), timeout=timeout, retries=0)
                found.append(a)
            except (NoResponse, BadReply):
                pass
        return found
