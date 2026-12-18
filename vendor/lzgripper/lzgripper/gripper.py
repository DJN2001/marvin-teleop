"""两指夹爪: 张开 / 闭合 / 限流夹持 / 回零。

位置不保存, 每次上电后先调用 home() 回零: 闭合限位为 0°, 张开位为 travel_deg (默认 180°)。
回零之前调用动作方法会抛 NotConfigured。

夹持: 把最大电流临时限制为夹持电流 (掉电不保存), 再朝闭合位运动。
碰到物体后夹持力被电流上限限制; 手指在到达闭合位之前停住, 判定为夹到物体。
"""
import time
from dataclasses import dataclass

from .errors import LZError, NotConfigured
from .motor import Motor


@dataclass
class GripResult:
    gripped: bool           # True = 在闭合位之前停住 (夹到物体)
    opening: float          # 停住时开口比例, 0 = 闭合, 1 = 张开
    position_deg: float     # 停住时的多圈角度
    current_A: float


class Gripper(Motor):
    def __init__(self, bus, addr=1, travel_deg=None, speed_rpm=30.0, move_current=2.0, grip_current=0.5,
                 mit_limits=None, open_deg=None, close_deg=None, acc_rpm_s=None, dec_rpm_s=None):
        super().__init__(bus, addr, mit_limits)
        self.open_deg, self.close_deg = open_deg, close_deg     # 当前上电周期内的坐标, home() 后有效
        self.travel_deg = travel_deg if travel_deg is not None else (
            open_deg - close_deg if open_deg is not None and close_deg is not None else None)
        self.speed_rpm = speed_rpm          # 张开/闭合/夹持/回零时的运动速度
        self.move_current = move_current    # 空行程运动的电流上限 A
        self.grip_current = grip_current    # 默认夹持电流 A (决定夹持力), 也是回零电流
        self.acc_rpm_s = acc_rpm_s          # 位置运动加速度; None = 不用梯形曲线 (位置速度控制)
        self.dec_rpm_s = dec_rpm_s          # 位置运动减速度; None = 与加速度相同
        self.contact_tol_deg = 2.0          # 距闭合位小于该值视为 "空夹" (未夹到物体)
        self.home_blank = 10                # 回零: 起动屏蔽采样数 (这些采样不判堵转)
        self.home_stall = 15                # 回零: 连续多少次采样满足堵转条件才算堵转
        self.home_rpm = 30.0                # 回零: 速度 rpm
        self.home_current = 1.0             # 回零: 电流上限 A; 不能太小, 否则零点不准
        self.home_moved_deg = None          # 最近一次回零撞零时实际移动的角度 (为 0 时可能本来就在零点)
        self.measured_travel_deg = None     # 最近一次回零检测到的行程
        self.home_ok = None                 # 检测行程 >= |travel_deg| 为 True; 被挡住为 False
        self.home_acc = 20.0                # 回零: 起转加速度 rpm/s (0 = 最大加速度, 冲击大)

    # ---------- 行程 ----------
    def set_range(self, open_deg, close_deg):
        """手动设定当前坐标下的张开/闭合位置 (同时更新 travel_deg); 掉电后失效, 需重新 home()"""
        if open_deg == close_deg:
            raise ValueError("open_deg 与 close_deg 不能相同")
        self.open_deg, self.close_deg = open_deg, close_deg
        self.travel_deg = open_deg - close_deg

    @property
    def homed(self):
        return self.open_deg is not None and self.close_deg is not None

    def _travel(self):
        if not self.homed:
            raise NotConfigured("上电后需要先回零: 调用 home() (或 set_range() 手动设定当前坐标下的两端位置)")
        return self.open_deg, self.close_deg

    def ratio_to_deg(self, ratio):
        o, c = self._travel()
        ratio = min(max(ratio, 0.0), 1.0)
        return c + (o - c) * ratio

    def deg_to_ratio(self, deg):
        o, c = self._travel()
        return min(max((deg - c) / (o - c), 0.0), 1.0)

    def opening(self):
        """当前开口比例 0~1"""
        return self.deg_to_ratio(self.status().total_deg)

    def _limit_current(self, amps):
        self.set_motion_params(max_A=amps, save=False)

    def _go(self, target, rpm):
        """位置运动: 设置了加速度时用梯形曲线, 否则用位置速度控制"""
        if self.acc_rpm_s:
            return self.move_trapezoid(target, rpm, self.acc_rpm_s, self.dec_rpm_s or self.acc_rpm_s)
        return self.move(target, rpm)

    # ---------- 回零 ----------
    def _seek_stall(self, direction, amps, rpm, limit_deg, timeout):
        """速度模式朝 direction (+1/-1) 运动直到堵转, 返回 (起点角度, 堵转时的 Status)。异常时先释放电机。

        堵转判定按采样次数计数, 不依赖时间:
          - 起动屏蔽: 前 home_blank 次采样只做方向/行程检查, 不判堵转 (起动瞬间电流大、转速未起来);
          - 连续堵转: 最近 home_stall 次采样内位置总变化 <= 0.5° 且每次电流都 >= 限流值的一半
            (看窗口内的位置变化, 不看瞬时转速)。
        """
        self._limit_current(amps)
        start = self.status().total_deg
        try:
            self.set_speed(direction * abs(rpm), self.home_acc)
            t0 = time.monotonic()
            n, win = 0, []
            while True:
                s = self.status()
                n += 1
                if s.fault:
                    from .errors import DeviceFault
                    raise DeviceFault(s.fault)
                if (s.total_deg - start) * direction < -3.0:
                    raise LZError(f"运动方向与预期相反 (角度变化 {s.total_deg - start:+.1f}°), 已中止")
                if abs(s.total_deg - start) > limit_deg:
                    raise LZError(f"已转过 {s.total_deg - start:+.1f}° 仍未堵转, 请检查方向和限位")
                if n > self.home_blank:
                    if abs(s.iq_A) >= 0.5 * amps:
                        win.append(s.total_deg)
                        win = win[-self.home_stall:]
                        if len(win) >= self.home_stall and max(win) - min(win) <= 0.5:
                            return start, s
                    else:
                        win = []                            # 电流没顶住: 还在自由运动, 重新计数
                if time.monotonic() - t0 > timeout:
                    raise TimeoutError(f"等待堵转超时 ({timeout}s)")
                time.sleep(0.02)
        except BaseException:
            try:
                self.free()
            except LZError:
                pass
            raise

    def home(self, current_A=None, speed_rpm=None, timeout=15.0, open_first=True):
        """回零, 返回 (open_deg, close_deg)。零点 (夹爪 0°) 是闭合限位。

        open_first=True (默认) 先张开再闭合再张开, 避免一上来就闭合把中间的东西夹坏:
          1. 朝张开方向撞张开限位 (手指先移到最开处);
          2. 朝闭合方向撞闭合限位, 该位置记为 close_deg (夹爪 0°), 同时测出实际行程 measured_travel_deg;
             open_deg = close_deg + travel_deg;
          3. 再张开 (等到位后才返回): 检测行程 >= |travel_deg| 时 home_ok = True, 退回 open_deg 停住;
             检测行程 <  |travel_deg| 时 home_ok = False: 闭合途中被挡住 (可能有异物), 零点可能不准,
             手指只张开到第 1 步测得的张开限位内侧 2°, 不会超出真实范围。
        open_first=False 只做闭合那一步, 停在闭合限位保持, home_ok 为 None。
        home_moved_deg 为第 1 步从起点移动的角度 (open_first=False 时为闭合移动的角度)。
        起转后角度往相反方向走超过 3°、转过 1.5 倍行程仍未堵转、出现故障或超时, 都会先释放电机再抛异常。
        回零电流默认取 home_current, 需大于机构摩擦, 又不要大到损坏限位。
        """
        if self.travel_deg is None or self.travel_deg == 0:
            raise NotConfigured("请先设置 travel_deg (张开位 - 闭合位, 带符号)")
        close_dir = -1 if self.travel_deg > 0 else 1        # 闭合方向
        limit = abs(self.travel_deg) * 1.5 + 10
        amps = current_A or self.home_current
        rpm = speed_rpm or self.home_rpm
        self.home_ok = self.measured_travel_deg = None

        open_limit = None
        if open_first:
            start, s = self._seek_stall(-close_dir, amps, rpm, limit, timeout)
            open_limit = s.total_deg
            self.home_moved_deg = abs(s.total_deg - start)
        start, s = self._seek_stall(close_dir, amps, rpm, limit, timeout)
        if not open_first:
            self.home_moved_deg = abs(s.total_deg - start)
        self.close_deg = s.total_deg
        self.open_deg = s.total_deg + self.travel_deg
        if not open_first:
            self.move_abs(self.close_deg)                   # 退出速度模式, 在限位处保持
            return self.open_deg, self.close_deg

        self.measured_travel_deg = abs(open_limit - self.close_deg)
        self.home_ok = self.measured_travel_deg >= abs(self.travel_deg) - 0.5
        self._limit_current(self.move_current)
        target = self.open_deg if self.home_ok else open_limit + close_dir * 2.0   # 被挡住时只张开到真实限位内侧
        self.move(target, rpm)
        try:                                                # 等到位再返回: 调用方紧接着锁定当前位置 (如 MIT) 时不会锁在半路
            self.wait_position(target, tol=self.contact_tol_deg, timeout=timeout)
        except TimeoutError:
            pass                                            # 到不了 (被挡住等): 不报错, 停在当前处
        return self.open_deg, self.close_deg

    def position(self, total_deg=None):
        """夹爪位置: 相对闭合限位的角度 (闭合 = 0, 张开 = travel_deg 的绝对值), 需已回零"""
        _, c = self._travel()
        if total_deg is None:
            total_deg = self.status().total_deg
        return (total_deg - c) * (1 if self.travel_deg > 0 else -1)

    # ---------- 动作 ----------
    def move_to(self, ratio, speed_rpm=None, wait=True, timeout=5.0):
        """移动到指定开口比例 (0 = 闭合, 1 = 张开)"""
        target = self.ratio_to_deg(ratio)
        self._limit_current(self.move_current)
        self._go(target, speed_rpm or self.speed_rpm)
        if wait:
            return self.wait_position(target, tol=self.contact_tol_deg, timeout=timeout)
        return self.last_status

    def open(self, wait=True, timeout=5.0):
        return self.move_to(1.0, wait=wait, timeout=timeout)

    release = open

    def close(self, wait=True, timeout=5.0):
        """空行程闭合到 close_deg (使用 move_current); 需要力控夹持请用 grip()"""
        return self.move_to(0.0, wait=wait, timeout=timeout)

    def grip(self, current_A=None, speed_rpm=None, wait=True, timeout=5.0):
        """以限定电流夹持。wait=True 时等待停住并返回 GripResult; 夹持力保持直到下一条运动命令。"""
        _, c = self._travel()
        self._limit_current(current_A or self.grip_current)
        self._go(c, speed_rpm or self.speed_rpm)
        if not wait:
            return None
        s = self.wait_stopped(timeout=timeout)
        return GripResult(gripped=abs(s.total_deg - c) > self.contact_tol_deg,
                          opening=self.deg_to_ratio(s.total_deg), position_deg=s.total_deg, current_A=s.iq_A)
