"""模拟从机: 实现足够多的命令以离线测试 SDK 与上位机 (类 serial.Serial 接口)。"""
import struct

from lzgripper import protocol as P


class SimMotor:
    def __init__(self, addr=1, baudrate=115200, step_deg=20.0):
        self.addr, self.baudrate, self.step = addr, baudrate, step_deg
        self.rx = bytearray()
        self.log = []                  # 收到的命令码
        self.drop = 0                  # 接下来丢弃 (不应答) 的帧数
        self.pos = 0.0
        self.target = None
        self.speed = 0.0
        self.mode = 0
        self.vel_dir = 0
        self.glitch = 0
        self.glitch_n = 0              # 速度命令后前 N 次采样人为置零速 (模拟起动)
        self.blocked = False
        self.noise = False              # 顶住时给转速读数加噪声
        self.max_A = 2.0
        self.obstacle = None           # (lo, hi): 手指无法进入的区间, 模拟被夹物体/限位
        self.obstacle2 = None          # 第二个区间 (如张开限位)
        self.motion = [1.0, 0.0, 10000, 0.5, 0.01, 2000]
        self.brake = 0
        self.timeout = (0, 5000, 0)
        self.user = [1, 2, 3, 4, 5, 0, 0, 0, 50, addr, 2, 0, 0, 6000, 3, 2000, 3, 85, 3, 1000]
        self.mit = (955, 4500, 1800, 500, 5)

    # --- serial 接口 ---
    port = "SIM"
    is_open = True

    def reset_input_buffer(self):
        self.rx.clear()

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def close(self):
        self.is_open = False

    def write(self, b):
        assert b[0] == P.HEAD_TX and P.crc16(b[:-2]) == struct.unpack("<H", b[-2:])[0]
        seq, addr, c, data = b[1], b[2], b[3], bytes(b[5:-2])
        self.log.append(c)
        if addr not in (self.addr, P.ADDR_BROADCAST, P.ADDR_COMMON):
            return
        d = self.handle(c, data)
        if addr == P.ADDR_BROADCAST or c in P.NO_REPLY or d is None:
            return
        if self.drop:
            self.drop -= 1
            return
        self.rx += P.build(seq, self.addr, c, d, P.HEAD_RX)

    # --- 行为 ---
    def _advance(self):
        if self.target is None and self.mode == 3 and self.vel_dir:
            nxt = self.pos + self.vel_dir * self.step
        elif self.target is None:
            self.speed = 0.0
            return
        else:
            nxt = self.pos + max(-self.step, min(self.step, self.target - self.pos))
        for ob in (self.obstacle, self.obstacle2):
            if ob:
                lo, hi = ob
                if self.pos >= hi > nxt:
                    nxt = hi
                elif self.pos <= lo < nxt:
                    nxt = lo
        self.speed = (nxt - self.pos) * 10
        self.blocked = self.target is None and self.mode == 3 and bool(self.vel_dir) and nxt == self.pos
        if self.glitch > 0 and self.target is None and self.mode == 3:     # 起动期: 零速但电流已顶到限流
            self.glitch -= 1
            self.speed, self.blocked, nxt = 0.0, True, self.pos
        self.pos = nxt

    def _status(self):
        self._advance()
        cnt = P.deg2cnt(self.pos)
        stalled_iq = self.speed == 0 and (self.target is not None or self.blocked)
        if self.blocked and self.noise:
            self._k = getattr(self, "_k", 0) + 1
            self.speed = (0.8, -0.3, 0.6, -0.7, 0.2)[self._k % 5]
        return struct.pack("<HiiiHHBBBB", cnt % P.COUNT_PER_REV, cnt, round(self.speed * 100),
                           round(self.max_A * 1000 if stalled_iq else 0),
                           2400, 10, 30, self.mode, int(self.mode != 0), 0)

    def handle(self, c, d):
        C = P.Cmd
        if c in (C.ABS_POS, C.REL_POS):
            v = P.cnt2deg(struct.unpack("<i", d)[0])
            self.target, self.mode = (v if c == C.ABS_POS else self.pos + v), 4
        elif c in (C.POS_SPEED, C.TRAPEZOID, C.POS_FILTER):
            rel, cnt = struct.unpack_from("<Bi", d)
            v = P.cnt2deg(cnt)
            self.target, self.mode = (self.pos + v if rel else v), 4
        elif c == C.FREE:
            self.target, self.mode = None, 0
        elif c == C.SPEED:
            rpm = struct.unpack_from("<i", d)[0]
            self.target, self.mode, self.vel_dir = None, 3, (rpm > 0) - (rpm < 0)
            self.glitch = self.glitch_n
        if c in P.STATUS_REPLY:
            return self._status()
        if c == C.VERSION:
            return struct.pack("<HHHBBBB12s", 1, 30303, 2, 3, 1, 3, 0, b"\x11" * 12)
        if c == C.CLEAR_FAULT:
            return b"\0"
        if c in (C.READ_MOTION, C.WRITE_MOTION, C.SAVE_MOTION):
            if d:
                self.motion = list(struct.unpack("<ffIffI", d))
                self.max_A = self.motion[5] / 1000
            return struct.pack("<ffIffI", *self.motion)
        if c in (C.READ_USER, C.WRITE_USER):
            if c == C.WRITE_USER:
                self.user[5:] = list(struct.unpack(P.USER_FMT, d))
                self.addr = self.user[9]
            return struct.pack("<5H8BHBHBBBH", *self.user)
        if c == C.READ_HW:
            return struct.pack("<16sBfffHH", b"SIM-MOTOR", 14, 0.5, 0.3, 0.1, 10, 1)
        if c == C.FILTER_PARAMS:
            return d[:] if d else struct.pack("<HfI", 50, 0.001, 1000)
        if c == C.COMM_TIMEOUT:
            if d:
                self.timeout = struct.unpack("<BHB", d)
            return struct.pack("<BHB", *self.timeout)
        if c == C.BRAKE:
            if d[0] != 0xFF:
                self.brake = d[0]
            return bytes([self.brake])
        if c == C.SET_ZERO:
            self.pos = 0.0
            return b"\x34\x12"
        if c == C.RESTORE_DEFAULT:
            return b""
        if c == C.MIT_LIMITS:
            if d:
                self.mit = struct.unpack("<5H", d)
            return struct.pack("<5H", *self.mit)
        if c in (C.MIT_STATE, C.MIT_CTRL):
            return (d[:5] if d else bytes(5)) + bytes([1, 30, 0, 0])
        return None
