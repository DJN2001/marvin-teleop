"""单台关节电机的高层接口。角度单位均为 ° (协议中一圈 16384 count), 速度 rpm, 电流 A。"""
import time
from dataclasses import dataclass

from . import protocol as P
from .errors import DeviceFault, LZError


@dataclass
class Status:
    angle_deg: float        # 单圈绝对角度
    total_deg: float        # 多圈绝对角度
    speed_rpm: float
    iq_A: float             # Q 轴电流 (力矩 = 力矩常数 × 电流)
    vbus_V: float
    ibus_A: float
    temp_C: int
    mode: str               # 关闭/电压控制/Q轴电流/速度/位置
    enabled: bool
    fault: int

    @property
    def fault_text(self):
        return P.fault_text(self.fault)


@dataclass
class MotionParams:
    pos_kp: float
    pos_ki: float
    max_rpm: float          # 位置模式最大速度
    spd_kp: float
    spd_ki: float
    max_A: float            # 速度/位置模式最大 Q 轴电流


class Motor:
    def __init__(self, bus, addr=1, mit_limits=None):
        self.bus = bus
        self.addr = addr
        self.mit_limits_cache = mit_limits or P.MitLimits()
        self.last_status = None

    def _req(self, cd, **kw):
        return self.bus.request(self.addr, *cd, mit_limits=self.mit_limits_cache, **kw)

    def _st(self, cd, **kw):
        info = self._req(cd, **kw)
        if info is None:            # 广播
            return None
        self.last_status = Status(**info)
        return self.last_status

    # ---------- 信息 / 状态 ----------
    def version(self):
        return self._req(P.read_version())

    def status(self):
        return self._st(P.read_status())

    def check(self):
        """读状态, 有故障时抛 DeviceFault"""
        s = self.status()
        if s.fault:
            raise DeviceFault(s.fault)
        return s

    def clear_fault(self):
        return self._req(P.clear_fault())["fault"]

    # ---------- 运动控制 (均返回执行后的 Status) ----------
    def set_current(self, amps, slope=0):
        """Q 轴电流 (力矩) 控制; slope A/s, 0 = 最大斜率"""
        return self._st(P.cur_ctrl(amps, slope))

    def set_speed(self, rpm, acc=0):
        """速度控制, 持续转动直到下一条命令; acc rpm/s, 0 = 最大加速度"""
        return self._st(P.speed_ctrl(rpm, acc))

    def move_abs(self, deg):
        """绝对位置 (多圈角度), 以位置模式最大速度运行"""
        return self._st(P.abs_pos(deg))

    def move_rel(self, deg):
        """相对当前位置转动。注意: 该命令不会自动重试, 以免重复动作。"""
        return self._st(P.rel_pos(deg))

    def move(self, deg, rpm, relative=False):
        """位置速度控制 (0x25)"""
        return self._st(P.pos_speed(deg, rpm, relative))

    def move_trapezoid(self, deg, rpm, acc, dec=None, relative=False):
        """梯形速度曲线位置控制; acc/dec rpm/s"""
        return self._st(P.trapezoid(deg, rpm, acc, acc if dec is None else dec, relative))

    def move_filtered(self, deg, rpm, relative=False):
        """位置滤波控制 (平滑, 适合连续跟随目标)"""
        return self._st(P.pos_filter(deg, rpm, relative))

    def go_home(self):
        """最短路径回原点 (转角不超过 180°)"""
        return self._st(P.go_home())

    def free(self):
        """释放电机 (停止输出, 电机可被自由转动)"""
        return self._st(P.free_motor())

    stop = free

    def set_zero(self):
        """将当前位置设为原点, 返回机械偏移量。夹爪请使用 Gripper.home() 回零"""
        return self._req(P.set_zero())["mech_off"]

    # ---------- 抱闸 ----------
    def brake(self, closed=None):
        """closed=None 读取; True 闭合; False 断开。返回当前是否闭合"""
        op = 0xFF if closed is None else int(bool(closed))
        return self._req(P.brake(op))["brake_closed"]

    # ---------- 参数 ----------
    def motion_params(self):
        return MotionParams(**self._req(P.read_motion()))

    def set_motion_params(self, save=False, **changes):
        """读-改-写运动控制参数, 例: set_motion_params(max_rpm=60, max_A=1.5, save=True)"""
        p = self.motion_params()
        for k, v in changes.items():
            if not hasattr(p, k):
                raise TypeError(f"未知参数 {k}")
            setattr(p, k, v)
        info = self._req(P.write_motion(p.pos_kp, p.pos_ki, p.max_rpm, p.spd_kp, p.spd_ki, p.max_A, save))
        return MotionParams(**info)

    def filter_params(self):
        return self._req(P.filter_params())

    def set_filter_params(self, bw_hz=50, inertia=0.001, ff_amps=1.0):
        return self._req(P.filter_params(bw_hz, inertia, ff_amps))

    def comm_timeout(self):
        return self._req(P.comm_timeout())

    def set_comm_timeout(self, enable, ms=5000, keep_fault=False, open_brake=False):
        """通信超时保护 (掉电不保存): 超过 ms 未收到命令则报通信故障并停机"""
        return self._req(P.comm_timeout(enable, ms, int(keep_fault) | int(open_brake) << 1))

    def user_params(self):
        return self._req(P.read_user())

    def _write_user(self, **changes):
        u = self.user_params()
        u.update(changes)
        return self._req(P.write_user(u, u["ver"]))

    def set_address(self, new_addr):
        """修改设备地址 (掉电保存)。成功后本对象的 addr 同步更新。"""
        if not 1 <= new_addr <= 254:
            raise ValueError("地址范围 1~254")
        self._write_user(addr=new_addr)
        self.addr = new_addr

    def set_baudrate(self, baud):
        """修改 RS485 波特率 (掉电保存), 需重新上电并以新波特率重新打开总线"""
        self._write_user(baud485=P.BAUDRATES.index(baud))

    def hw_params(self):
        return self._req(P.read_hw())

    def calibrate_encoder(self):
        """编码器校准: 电机必须空载且转动不受阻碍; 校准中可调用 free() 中止"""
        return self._st(P.calibrate(), retries=0)

    def restore_defaults(self):
        """恢复默认参数 (地址/编码器校准/硬件参数不变)"""
        return self._req(P.restore_default())

    def restart(self):
        self._req(P.restart())

    # ---------- MIT ----------
    def mit_limits(self):
        info = self._req(P.mit_limits())
        self.mit_limits_cache = P.MitLimits(info["pos_max"], info["vel_max"], info["t_max"],
                                            info["kp_max"], info["kd_max"])
        return self.mit_limits_cache

    def set_mit_limits(self, limits):
        info = self._req(P.mit_limits(limits))
        self.mit_limits_cache = P.MitLimits(info["pos_max"], info["vel_max"], info["t_max"],
                                            info["kp_max"], info["kd_max"])
        return self.mit_limits_cache

    def mit(self, pos_rad, vel_rad_s=0, kp=0, kd=0, torque_nm=0):
        """MIT 运控: T = kp·(p - p_cur) + kd·(v - v_cur) + t_ff。超过限幅的值会被截断"""
        return self._req(P.mit_ctrl(pos_rad, vel_rad_s, kp, kd, torque_nm, self.mit_limits_cache))

    def mit_state(self):
        return self._req(P.read_mit_state())

    # ---------- 等待工具 ----------
    def wait_until(self, pred, timeout=5.0, period=0.02):
        """轮询状态直到 pred(Status) 为真, 返回该 Status; 超时抛 TimeoutError; 出现故障抛 DeviceFault"""
        deadline = time.monotonic() + timeout
        while True:
            s = self.status()
            if s.fault:
                raise DeviceFault(s.fault)
            if pred(s):
                return s
            if time.monotonic() > deadline:
                raise TimeoutError(f"等待超时 ({timeout}s), 当前 {s}")
            time.sleep(period)

    def wait_position(self, deg, tol=1.0, timeout=5.0):
        return self.wait_until(lambda s: abs(s.total_deg - deg) <= tol, timeout)

    def wait_stopped(self, rpm_tol=0.5, settle=0.1, timeout=5.0):
        """等待转速持续 settle 秒低于 rpm_tol"""
        since = [None]

        def still(s):
            if abs(s.speed_rpm) > rpm_tol:
                since[0] = None
                return False
            since[0] = since[0] or time.monotonic()
            return time.monotonic() - since[0] >= settle
        return self.wait_until(still, timeout)


__all__ = ["Motor", "Status", "MotionParams", "LZError"]
