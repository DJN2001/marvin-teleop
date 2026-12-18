"""LZ 两指夹爪 RS485 协议 (V3) 帧编解码, 纯函数, 无 IO。

帧格式: [头 1B][序号 1B][地址 1B][命令 1B][长度 1B][数据 N B][CRC16_MODBUS 2B 低字节在前]
主机帧头 0xAE, 从机应答帧头 0xAC, 应答序号与请求一致。所有多字节字段为小端。
地址 0 = 广播 (执行但不应答), 255 = 公共地址 (总线上只接一台时使用)。

构帧函数统一返回 (cmd, data) 元组, 交给 Bus.request / Bus.transact 发送。
"""
import struct

HEAD_TX, HEAD_RX = 0xAE, 0xAC
ADDR_BROADCAST, ADDR_COMMON = 0x00, 0xFF
COUNT_PER_REV = 16384
BAUDRATES = [921600, 460800, 115200, 57600, 38400, 19200, 9600]   # 下标即用户参数中的编码
CAN_BAUDS = ["1M", "500K", "250K", "125K", "100K"]
ENCODERS = ["AS504x_SPI", "Ma7xx_SPI", "MT6835_SPI", "TLx5012_SSI", "AS504x_PWM", "Tamagawa"]
MODES = {0: "关闭", 1: "电压控制", 2: "Q轴电流", 3: "速度", 4: "位置"}
FAULT_BITS = {0: "电压", 1: "电流", 2: "温度", 3: "编码器", 5: "通信", 6: "硬件", 7: "软件"}


class Cmd:
    RESTART = 0x00
    VERSION = 0x0A
    STATUS = 0x0B
    CLEAR_FAULT = 0x0F
    READ_USER = 0x10
    WRITE_USER = 0x11
    READ_HW = 0x12
    WRITE_HW = 0x13
    READ_MOTION = 0x14
    WRITE_MOTION = 0x15
    SAVE_MOTION = 0x16
    FILTER_PARAMS = 0x17
    SET_ZERO = 0x1D
    CALIBRATE = 0x1E
    RESTORE_DEFAULT = 0x1F
    CURRENT = 0x20
    SPEED = 0x21
    ABS_POS = 0x22
    REL_POS = 0x23
    HOME = 0x24
    POS_SPEED = 0x25
    TRAPEZOID = 0x26
    POS_FILTER = 0x27
    COMM_TIMEOUT = 0x2D
    BRAKE = 0x2E
    FREE = 0x2F
    MIT_LIMITS = 0x30
    MIT_STATE = 0x31
    MIT_CTRL = 0x32


# 应答数据与 0x0B 实时数据格式相同的命令
STATUS_REPLY = {Cmd.STATUS, Cmd.CALIBRATE, Cmd.CURRENT, Cmd.SPEED, Cmd.ABS_POS, Cmd.REL_POS, Cmd.HOME,
                Cmd.POS_SPEED, Cmd.TRAPEZOID, Cmd.POS_FILTER, Cmd.FREE}
# 不应答的命令
NO_REPLY = {Cmd.RESTART}


def fault_text(code):
    names = [n for i, n in FAULT_BITS.items() if code >> i & 1]
    return "无故障" if not code else "故障: " + "/".join(names)


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def build(seq, addr, cmd, data=b"", head=HEAD_TX):
    if len(data) > 248:
        raise ValueError("数据域最长 248 字节")
    body = bytes([head, seq & 0xFF, addr & 0xFF, cmd & 0xFF, len(data)]) + bytes(data)
    return body + struct.pack("<H", crc16(body))


class Frame:
    __slots__ = ("seq", "addr", "cmd", "data", "raw")

    def __init__(self, raw):
        self.raw = bytes(raw)
        self.seq, self.addr, self.cmd = raw[1], raw[2], raw[3]
        self.data = self.raw[5:-2]

    def __repr__(self):
        return f"Frame(seq={self.seq}, addr={self.addr}, cmd=0x{self.cmd:02X}, data={self.data.hex(' ')})"


def extract(buf, head=HEAD_RX):
    """从字节缓冲中取出一帧 -> (Frame 或 None, 应丢弃的字节数)。CRC 错误时向后滑动 1 字节重新同步。"""
    i = buf.find(bytes([head]))
    if i < 0:
        return None, len(buf)
    if len(buf) - i < 5:
        return None, i
    n = 7 + buf[i + 4]
    if len(buf) - i < n:
        return None, i
    raw = buf[i:i + n]
    if crc16(raw[:-2]) != struct.unpack_from("<H", raw, n - 2)[0]:
        return None, i + 1
    return Frame(raw), i + n


# ---------- MIT 打包 ----------
class MitLimits:
    """MIT 模式各量的映射范围, 必须与驱动器内配置 (命令 0x30) 一致。"""

    def __init__(self, pos=95.5, vel=45.0, torque=18.0, kp=500.0, kd=5.0):
        self.pos, self.vel, self.torque, self.kp, self.kd = pos, vel, torque, kp, kd

    def __repr__(self):
        return f"MitLimits(pos={self.pos}, vel={self.vel}, torque={self.torque}, kp={self.kp}, kd={self.kd})"


def _f2u(x, lo, hi, bits):
    x = min(max(x, lo), hi)
    return int((x - lo) / (hi - lo) * ((1 << bits) - 1))


def _u2f(u, lo, hi, bits):
    return u / ((1 << bits) - 1) * (hi - lo) + lo


def mit_pack(p, v, kp, kd, t, L=None):
    L = L or MitLimits()
    pu = _f2u(p, -L.pos, L.pos, 16)
    vu = _f2u(v, -L.vel, L.vel, 12)
    ku = _f2u(kp, 0, L.kp, 12)
    du = _f2u(kd, 0, L.kd, 12)
    tu = _f2u(t, -L.torque, L.torque, 12)
    return bytes([pu >> 8, pu & 255, vu >> 4, ((vu & 15) << 4) | (ku >> 8), ku & 255,
                  du >> 4, ((du & 15) << 4) | (tu >> 8), tu & 255])


def mit_unpack(d, L=None):
    """MIT 状态数据域: pos(16b) vel(12b) T(12b) status temp ..."""
    L = L or MitLimits()
    pu = d[0] << 8 | d[1]
    vu = d[2] << 4 | d[3] >> 4
    tu = (d[3] & 15) << 8 | d[4]
    return {"pos_rad": _u2f(pu, -L.pos, L.pos, 16), "vel_rad_s": _u2f(vu, -L.vel, L.vel, 12),
            "torque_nm": _u2f(tu, -L.torque, L.torque, 12),
            "mit_mode": bool(d[5] & 1), "fault": bool(d[5] & 2), "temp_C": d[6]}


# ---------- 构造数据域: 返回 (cmd, data) ----------
def deg2cnt(deg):
    return round(deg / 360 * COUNT_PER_REV)


def cnt2deg(cnt):
    return cnt * 360 / COUNT_PER_REV


def cmd(c, data=b""):          return c, bytes(data)
def restart():                 return cmd(Cmd.RESTART)
def read_version():            return cmd(Cmd.VERSION)
def read_status():             return cmd(Cmd.STATUS)
def clear_fault():             return cmd(Cmd.CLEAR_FAULT)
def read_user(ver=3):          return cmd(Cmd.READ_USER, bytes([ver, 0]))
def read_hw():                 return cmd(Cmd.READ_HW)
def read_motion():             return cmd(Cmd.READ_MOTION)
def set_zero():                return cmd(Cmd.SET_ZERO)
def calibrate():               return cmd(Cmd.CALIBRATE)
def restore_default():         return cmd(Cmd.RESTORE_DEFAULT)
def go_home():                 return cmd(Cmd.HOME)
def free_motor():              return cmd(Cmd.FREE)
def brake(op):                 return cmd(Cmd.BRAKE, bytes([op]))       # 0断开 1闭合 0xFF读
def read_mit_state():          return cmd(Cmd.MIT_STATE)


def cur_ctrl(amps, slope=0):   # slope A/s, 0=最大斜率
    return cmd(Cmd.CURRENT, struct.pack("<iI", round(amps * 1000), round(abs(slope) * 1000)))


def speed_ctrl(rpm, acc=0):    # acc rpm/s, 0=最大加速度
    return cmd(Cmd.SPEED, struct.pack("<iI", round(rpm * 100), round(abs(acc) * 100)))


def abs_pos(deg):              return cmd(Cmd.ABS_POS, struct.pack("<i", deg2cnt(deg)))
def rel_pos(deg):              return cmd(Cmd.REL_POS, struct.pack("<i", deg2cnt(deg)))


def pos_speed(deg, rpm, relative=False):
    return cmd(Cmd.POS_SPEED, struct.pack("<BiI", int(relative), deg2cnt(deg), round(abs(rpm) * 100)))


def trapezoid(deg, rpm, acc, dec, relative=False):
    return cmd(Cmd.TRAPEZOID, struct.pack("<BiIII", int(relative), deg2cnt(deg), round(abs(rpm) * 100),
                                          round(abs(acc) * 100), round(abs(dec) * 100)))


def pos_filter(deg, rpm, relative=False):
    return cmd(Cmd.POS_FILTER, struct.pack("<BiI", int(relative), deg2cnt(deg), round(abs(rpm) * 100)))


def write_motion(pos_kp, pos_ki, max_rpm, spd_kp, spd_ki, max_amps, save=False):
    return cmd(Cmd.SAVE_MOTION if save else Cmd.WRITE_MOTION,
               struct.pack("<ffIffI", pos_kp, pos_ki, round(max_rpm * 100), spd_kp, spd_ki, round(max_amps * 1000)))


def filter_params(bw_hz=None, inertia=0.001, ff_amps=1.0):
    """bw_hz=None 表示读取"""
    if bw_hz is None:
        return cmd(Cmd.FILTER_PARAMS)
    return cmd(Cmd.FILTER_PARAMS, struct.pack("<HfI", int(bw_hz), inertia, round(ff_amps * 1000)))


def comm_timeout(enable=None, ms=5000, action=0):
    """enable=None 表示读取; action: Bit0 通信故障不可软件清除, Bit1 断开抱闸"""
    if enable is None:
        return cmd(Cmd.COMM_TIMEOUT)
    return cmd(Cmd.COMM_TIMEOUT, struct.pack("<BHB", int(enable), int(ms), int(action)))


def mit_limits(L=None):
    """L=None 表示读取; 否则写入并掉电保存"""
    if L is None:
        return cmd(Cmd.MIT_LIMITS)
    return cmd(Cmd.MIT_LIMITS, struct.pack("<5H", round(L.pos * 10), round(L.vel * 100), round(L.torque * 100),
                                           round(L.kp), round(L.kd)))


def mit_ctrl(p, v, kp, kd, t, L=None):
    return cmd(Cmd.MIT_CTRL, mit_pack(p, v, kp, kd, t, L))


USER_FIELDS = ("enc_model", "dir_rev", "enc2", "spd_filter", "addr", "baud485", "baudcan", "func",
               "vmax", "ov_delay", "imax", "oc_delay", "tmax", "ot_delay", "cur_bw")
USER_FMT = "<8BHBHBBBH"


def write_user(u, ver=3):
    """u: parse(0x10) 返回的原始字段 dict (只写 USER_FIELDS, 使用原始编码值); ver<3 时不含电流环增益"""
    data = struct.pack(USER_FMT, *(int(u[k]) for k in USER_FIELDS))
    return cmd(Cmd.WRITE_USER, data if ver >= 3 else data[:-2])


# ---------- 应答解析 ----------
def _status(d):
    a, tot, sp, iq, v, i, t, run, en, f = struct.unpack_from("<HiiiHHBBBB", d)
    return {"angle_deg": cnt2deg(a), "total_deg": cnt2deg(tot),
            "speed_rpm": sp / 100, "iq_A": iq / 1000, "vbus_V": v / 100, "ibus_A": i / 100,
            "temp_C": t, "mode": MODES.get(run, run), "enabled": bool(en), "fault": f}


def parse(c, d, L=None):
    """c: 命令码, d: 数据域 -> dict; 无法识别或长度不符返回 None"""
    try:
        if c in STATUS_REPLY:
            return _status(d)
        if c == Cmd.VERSION:
            boot, app, hw, r485, rmb, rcan, rco, uid = struct.unpack_from("<HHHBBBB12s", d)
            return {"boot": boot, "app": app, "hw": hw, "rs485_ver": r485, "modbus_ver": rmb,
                    "can_ver": rcan, "canopen_ver": rco, "uid": uid.hex().upper()}
        if c == Cmd.CLEAR_FAULT:
            return {"fault": d[0]}
        if c in (Cmd.READ_USER, Cmd.WRITE_USER):
            ver = 3 if len(d) >= 28 else 2
            d = d + bytes(max(0, 28 - len(d)))      # V1/V2 无电流环增益字段, 补 0
            vals = struct.unpack_from("<5H" + USER_FMT[1:], d)
            r = dict(zip(("elec_off", "mech_off", "u_off", "v_off", "w_off") + USER_FIELDS, vals))
            r["ver"] = ver
            return r
        if c in (Cmd.READ_HW, Cmd.WRITE_HW):
            name, poles, res, ind, kt, num, den = struct.unpack_from("<16sBfffHH", d)
            return {"name": name.split(b"\0")[0].decode("ascii", "replace"), "poles": poles,
                    "R_ohm": res, "L_mH": ind, "kt": kt, "ratio": num / den if den else 0}
        if c in (Cmd.READ_MOTION, Cmd.WRITE_MOTION, Cmd.SAVE_MOTION):
            pkp, pki, plim, skp, ski, slim = struct.unpack_from("<ffIffI", d)
            return {"pos_kp": pkp, "pos_ki": pki, "max_rpm": plim / 100,
                    "spd_kp": skp, "spd_ki": ski, "max_A": slim / 1000}
        if c == Cmd.FILTER_PARAMS:
            bw, inertia, ff = struct.unpack_from("<HfI", d)
            return {"bw_hz": bw, "inertia": inertia, "ff_A": ff / 1000}
        if c == Cmd.SET_ZERO:
            return {"mech_off": struct.unpack_from("<H", d)[0]}
        if c == Cmd.RESTORE_DEFAULT:
            return {}
        if c == Cmd.COMM_TIMEOUT:
            en, ms, act = struct.unpack_from("<BHB", d)
            return {"to_enable": en, "to_ms": ms, "to_action": act}
        if c == Cmd.BRAKE:
            return {"brake_closed": bool(d[0])}
        if c == Cmd.MIT_LIMITS:
            pm, vm, tm, kpm, kdm = struct.unpack_from("<5H", d)
            return {"pos_max": pm / 10, "vel_max": vm / 100, "t_max": tm / 100, "kp_max": kpm, "kd_max": kdm}
        if c in (Cmd.MIT_STATE, Cmd.MIT_CTRL):
            return mit_unpack(d, L)
    except (struct.error, IndexError):
        pass
    return None
