"""2D 项目：扫描 → 夹三个黄球 → 放进车斗 (90, 150)。沿用 Lab 2/3/4/5 的程序，不改 scaffold 和 Lab 文件。

在 30529-miniarm 文件夹里运行（机械臂会不会动由 .env 的 ARM_SIM 决定）：

    python -m app.vault_2d test                                   # 离线自检，不需要相机和机械臂
    python -m app.vault_2d plan --ball 0 100 --ball 40 110 --rim 50  # 只算路径、打印舵机指令，不连机械臂
    python -m app.vault_2d scan                                   # 机械臂转几个视角，只找球
    python -m app.vault_2d pick                                   # 扫描，只夹最远的一个，提起后等 Enter 松开
    python -m app.vault_2d pick --ball 0 100                      # 同上，但用手输的球心 x,y
    python -m app.vault_2d run --rim 50                           # 扫描 → 夹全部球 → 放进车斗
    python -m app.vault_2d run --rim 50 --window                  # 开实时画面窗口，用窗口里的按钮开始
    python -m app.vault_2d run --rim 30 --special                  # 3 个球放完后等你摆特殊物品，按 Enter 再扫一遍夹它
    python -m app.vault_2d calib                                  # 赛场标定：正前方空着，量指尖在低处偏多少，存 out/tip_error.json（约 2 到 3 分钟）

--rim 是车斗边沿到 A3 纸面的高度 (mm)，用尺子量，没有默认值。--speed 默认 1（12-03 真机测过 90°/s 到位误差不变；第一次带球先用 0.5）。
坐标都是 Frame B (mm)，角度是度。倾斜角 tilt：0 = 夹爪竖直向下，正 = 指尖朝外（离底座更远）。
"""
from __future__ import annotations

import argparse
import dataclasses
import json
import time
from dataclasses import dataclass

import numpy as np

import app.camera as lab5
from app.forward_kinematics import A4, SERVO_OFFSET, fk, joint_to_servo
from app.inverse_kinematics import A2, A3, D1, within_limits
from scaffold.arm import LIMITS, Arm, JointAngles
from scaffold.config import OUT

# ---------------------------------------------------------------- 题目给的数
BALL_Z = lab5.STANDS["25"]        # 邮件：球座固定 25 mm，球心在 Frame B 的高度
DROP_XY = (90.0, 150.0)           # 邮件：车斗中心
MAT_Z = -13.0                     # A3 纸面在 Frame B 的高度（邮件：和 Lab 5 一样）

# ---------------------------------------------------------------- 你实测后再改的数
RADIAL_AIM = 0.0                  # 夹爪沿半径方向的修正 (mm)：夹爪总是偏外 3 mm 就填 -3。现在没测够，先 0
DROP_CLEAR = 8.0                  # 松爪时球底比车斗边沿高多少 mm
TRAVEL_EXTRA = 20.0               # 转向车斗时指尖比松爪点再高多少 mm：12-03 晚车斗 80 mm 时只高出边沿约 10 mm，
                                  # 真机抬升滞后，还在抬就横移，蹭到车斗（12-03 车斗 70×70 mm；12-04 赛场 50×50，投球点在中心）

# ---------------------------------------------------------------- 选择（不是测量值）
CLEAR = lab5.CLEAR                # 指尖比球顶高多少（Lab 5）
HIGH_Z = 60.0                     # 指尖在这个高度以上才转底座：球顶 33，新 vault 边沿 37（纸面算 50 mm）
CARRY = (140.0, 90.0, 35.0)       # 收回 / 停放的姿态 (r, z, tilt)：肘舵机 140，不用旧的 168（12-03 从那里重连后，肘没到位，多折了约 35 度）
LOOK = (100.0, 140.0, 55.0)       # 看纸面的姿态。12-03 真机：旧的 (100, 120, 45) 把远处的球切在图边；这个按实测的相机下垂算，够得着的 1332 个点看到 1331 个
# 扫描视角 (底座角, r, z, tilt)。12-03 晚换：旧的 3 个 LOOK 看不到 85 mm 以内，还要再补 3 张近处，最坏 18 s。
# 纸面两侧窄（x ±118），侧面用低一点、近一点的 SIDE_LOOK；前方深，用 LOOK。按真机照片的标记反算出的相机位姿算覆盖
# （试过的前方 (100, 130, 50) 真机比模型多垂 8 度、低 19 mm，漏了左上角 (-102, 162)，不用）：
# 纸面上够得着、离 vault 45 mm 外的点完整看到 98.6%；漏的只有正前方 r 80–90 一小块，它们在图边露一部分，补拍用 SIDE_LOOK 能看全
SIDE_LOOK = (100.0, 110.0, 40.0)
VIEWS = [(50.0, *SIDE_LOOK), (10.0, *LOOK), (-55.0, *SIDE_LOOK)]
RELOOK_NEAR = 120.0               # 补拍：半个球离底座比这近用 SIDE_LOOK，远用 LOOK（真机位姿算：SIDE 看全 80–150，LOOK 看全 90–200）
# 颜色范围 (色相, 饱和度, 亮度)，12-03 真机照片量的：高处相机把球拍白（饱和度 77 起），低处有阴影时球变橙（色相 17 起）；
# vault 高处饱和度 78 起、阴影里亮度 63 起。旧范围（色相 20 起、饱和度 90 / 120 起）这两种情况都漏。
# 12-03 赛场：球座的影子落在白纸上被染黄（亮度 112–158），和球连成一块、不够圆，被漏掉；球本身亮度 227 起，所以亮度下限 110 → 170
YELLOW = ((15, 55, 170), (38, 255, 255))
BLUE = ((88, 60, 50), (115, 255, 255))
BALL_AREA, BALL_ROUND, VAULT_AREA = 600, 0.6, 2500       # 像素；圆度：圆是 1，实测球 0.76 以上，别的黄褐色块 0.5 以下
VAULT_H = 55.0                    # vault 边沿离纸面多高 (mm)。给了 --rim 就用 --rim。12-04 赛场车斗 50×50×47 mm，按 55 留余量（12-03 测试用的旧车厢是 27、80）
CALIB_R = (105.0, 125.0, 145.0, 160.0)   # 标定的半径 (mm)，球座上的球心离底座轴多远；中间插值。
# 12-03 晚试过加 170、180：肩舵机指令过了约 172 以后偏差突变（补偿一轮就偏 6 mm），r 180 补偿后标记不够 6 个、标定中断，所以退回只量到 160
CALIB_REPEAT, CALIB_WARN = 2, 2.0        # 每个半径下去几遍；两遍差、或补偿后剩的超过这么多 mm 就提醒
CALIB_ROUNDS, CALIB_GOOD = 3, 1.0        # 最多补几轮；剩下不到这么多 mm 就不再补
CALIB_WAIT = 3.0                         # 下到位后等多久再拍，等指令和照片都稳定
ON_STAND = 0.95                   # 球的像素半径 / 按球座高度该有的半径，小于它就不在球座上（12-03：球座上 1.02–1.10，纸上 0.86）
N_BALLS = 3                       # 比赛摆几个球：扫描时凑齐这么多个完整的球就不再转下一个视角（12-03 晚加，省一两个视角）
IN_VAULT = 40.0                   # 离放球点比这近的球当作已经在车斗里 (mm)
MERGE_MM = 14.0                   # 不同视角的两个位置比这更近，就当同一个球
MAX_POSE_GAP = 30.0               # 标记算出的相机位置和关节算出的差太多 (mm)，说明机械臂没到位：停下（12-03 的实测）
DT = 0.02                         # 每步时间，s
FAST_DEG = 90.0                   # 高处转移的关节峰值速度 deg/s（再乘 --speed）；驱动实测上限约 95。12-03 晚从 70 提上来
MID_MM, MID_DEG = 80.0, 60.0      # 离开球、接近球正上方、进出车斗。12-03 晚从 60/45 提上来
SLOW_MM, SLOW_DEG = 25.0, 20.0    # 最后下到球：慢（标定按这个速度测的，别改）
JAW_WAIT = 0.5                    # 合爪 / 松爪后等多久再动 (s)。12-03 晚从 0.8 缩短
SETTLE = 0.3                      # 停下后等多久再拍（位置用照片自己的标记算，照片旧一点也不影响）
PICK_OPEN = 60.0                  # 下去夹球时夹爪只开到这里（全开 10，夹紧 92）：12-03 赛场全开把 62 mm 外的球扫倒了，60 用户看过够宽
SPECIAL = YELLOW                  # 12-04：比赛的特殊物品（黄色轮胎）和球同色，用球的范围。旧的宽范围 ((15, 55, 120), (72, 255, 255)) 把机械臂底座的木板（HSV 24/88/128）认成了特殊物品
_OLD_SPECIAL = ((15, 55, 120), (72, 255, 255))   # 旧：特殊物品的颜色：12-03 赛场的方块在相机里色相 36–63（随位置和光线变，看着偏绿），比球的范围宽；vault 的蓝从 88 起
SPECIAL_AREA = 800                # 特殊物品至少多少像素。球约 3800–4600；比赛物品比测试的小，3000 会漏。12-03 照片里门槛 400 也没误认（车斗里的球碎片按 IN_VAULT 排除）
SPECIAL_Z = MAT_Z + 25.0 + 1.5    # 夹特殊物品时爪子中心的高度：支座顶上 1.5 mm（12-03 方片约 3 mm 厚、39 mm 宽，放在 25 mm 支座上）
SPECIAL_FLOOR = -8.0              # 夹特殊物品时指尖可以低到这里（纸面 -13）；12-03 真机夹方片用的就是它
FLOOR_Z = 2.0                     # 指尖不许低于这个高度（纸面在 -13）
# 离底座近的（12-03 晚加）：原地抬高会挨着肩、肘折不过来，所以高处姿态往外挪、抬起时边抬边往外挪
NEAR_TILT = -40.0                 # 别的倾斜都不行时，夹爪最多往里斜到这里（原来只到 -15）
NEAR_STEP, NEAR_MAX = 5.0, 60.0   # 高处 / 抬起够不到时，每次往外挪多少、最多挪多少 (mm)


class Unreachable(Exception):
    pass


class NotThere(Exception):
    """机械臂没到指令的位置（电量、卡住），继续下去会夹错地方。"""


@dataclass(frozen=True)
class Pose:
    """柱坐标：底座角 phi、指尖到底座轴的距离 r、高度 z、倾斜 tilt。"""
    phi: float
    r: float
    z: float
    tilt: float


# ---------------------------------------------------------------- 倾斜逆解
def ik_tilt(p: Pose, gripper: float) -> JointAngles:
    """指尖到 p 的关节角，肘在上。先由倾斜角从指尖退回腕心，剩下就是 Lab 3 的两连杆。"""
    t = np.radians(p.tilt)
    wr = p.r - A4 * np.sin(t)                 # 腕心离底座轴
    wz = p.z + A4 * np.cos(t) - D1            # 腕心比肩高多少
    s = np.hypot(wr, wz)
    c3 = (s ** 2 - A2 ** 2 - A3 ** 2) / (2 * A2 * A3)
    if abs(c3) > 1:
        raise Unreachable(f"r {p.r:.0f}, z {p.z:.0f}, tilt {p.tilt:.0f}：两根连杆够不到")
    q3 = np.degrees(np.arccos(c3))
    psi = np.degrees(np.arccos(np.clip((A2 ** 2 + s ** 2 - A3 ** 2) / (2 * A2 * s), -1, 1)))
    q2 = 90 - (np.degrees(np.arctan2(wz, wr)) + psi)
    return JointAngles(p.phi, q2, q3, q2 + q3 - 180 + p.tilt, gripper)   # Lab 3 的 q4 再加倾斜角


def margin(q: JointAngles) -> float:
    """离舵机极限最近的那个关节还剩几度（负 = 超限）。"""
    s = joint_to_servo(q).as_dict()
    return min(min(s[n] - LIMITS[n][0], LIMITS[n][1] - s[n]) for n in ("base", "shoulder", "elbow", "wrist"))


def best_tilt(phi: float, points, near: float = 0.0) -> float:
    """同时够得到 points（每个是 tilt → (r, z)）的倾斜角里，离 near 最近的。
    先要求留 5 度，不行就 3 度，再不行 0.5 度（远处的球：12-03 实测肩舵机到 179.5 也能夹）。"""
    for need in (5.0, 3.0, 0.5):
        good = []
        for t in np.arange(-15.0, 91.0, 1.0):
            try:
                if min(margin(ik_tilt(Pose(phi, *f(t), t), 10)) for f in points) >= need:
                    good.append(t)
            except Unreachable:
                pass
        if good:
            return float(min(good, key=lambda t: abs(t - near)))
    good = []                                                  # 最后一档：离底座很近时夹爪往里斜（12-03 晚加；只在前面都不行时用，原来能到的不变）
    for t in np.arange(NEAR_TILT, -15.0, 1.0):
        try:
            if min(margin(ik_tilt(Pose(phi, *f(t), t), 10)) for f in points) >= 0.5:
                good.append(t)
        except Unreachable:
            pass
    if good:
        return float(min(good, key=lambda t: abs(t - near)))
    raise Unreachable("没有一个倾斜角能让所有舵机留 0.5 度余量")


def tip_for(r: float, z: float, tilt: float, depth: float | None = None) -> tuple:
    """球心在 (r, z) 时指尖该在哪。Lab 5 grasp_tips 的几何，推广到倾斜：
    沿夹爪方向多伸 (A4 - GRIP_POINT[0]) + 2，再往回退 GRIP_POINT[1]。tilt = 0 时和 grasp_tips 一样。"""
    t = np.radians(tilt)
    along = np.array([np.sin(t), -np.cos(t)])          # 夹爪方向 (r, z)
    side = np.array([np.cos(t), np.sin(t)])            # y4：竖直时朝外
    d = (A4 - lab5.GRIP_POINT[0]) + 2.0 if depth is None else depth     # 球心沿夹爪方向离指尖多远（平时 7 mm）
    p = np.array([r, z]) + d * along - lab5.GRIP_POINT[1] * side
    return float(p[0] + RADIAL_AIM), float(p[1])


def polar(x: float, y: float) -> tuple:
    return float(np.degrees(np.arctan2(-x, y))), float(np.hypot(x, y))   # 底座角, r（Lab 3 的 q1）


# ---------------------------------------------------------------- 路径
def segment(a: Pose, b: Pose, gripper: float, mm_s: float, deg_s: float, floor: float = FLOOR_Z) -> list:
    """a 到 b 在 (phi, r, z, tilt) 上线性插值，返回每步关节角。任何一步超限或太低就 Unreachable。"""
    qa, qb = ik_tilt(a, gripper), ik_tilt(b, gripper)
    turn = max(abs(x - y) for x, y in zip(dataclasses.astuple(qa), dataclasses.astuple(qb)))
    dist = np.hypot(b.r - a.r, b.z - a.z)
    n = max(1, int(np.ceil(max(dist / (mm_s * DT), turn / (deg_s * DT)))))
    while True:
        out, last, biggest = [], qa, 0.0
        for k in range(1, n + 1):
            u = k / n
            p = Pose(*(x + (y - x) * u for x, y in zip(dataclasses.astuple(a), dataclasses.astuple(b))))
            q = ik_tilt(p, gripper)
            if not within_limits(joint_to_servo(q)):
                raise Unreachable(f"路上超出舵机范围：{np.round(list(joint_to_servo(q).as_dict().values()), 1).tolist()}")
            if p.z < floor:
                raise Unreachable(f"路上指尖高度 {p.z:.1f}，太低")
            biggest = max(biggest, max(abs(x - y) for x, y in zip(dataclasses.astuple(q), dataclasses.astuple(last))))
            out.append(q)
            last = q
        if biggest <= 1.2 * deg_s * DT or n > 4000:       # 指尖匀速时关节不一定匀速：有一步太快就加密
            return out
        n = int(np.ceil(n * biggest / (deg_s * DT)))


def ramp(q0: JointAngles, q1: JointAngles, peak: float) -> list:
    """关节一起从 q0 到 q1，起步和停下平滑（位置走 u²(3-2u)，最快处是平均的 1.5 倍），最快的关节峰值 peak deg/s。
    先整条检查：舵机范围；指尖不许比两端低 3 mm 以上。"""
    a, b = np.array(dataclasses.astuple(q0)), np.array(dataclasses.astuple(q1))
    n = max(1, int(np.ceil(1.5 * np.abs(b - a)[:4].max() / (peak * DT))))
    out = [JointAngles(*(a + (b - a) * u * u * (3 - 2 * u))) for u in np.arange(1, n + 1) / n]
    if not all(within_limits(joint_to_servo(q)) for q in out):
        raise Unreachable("路上超出舵机范围")
    low = min(fk(q)[2] for q in out)
    if low < min(fk(q0)[2], fk(q1)[2]) - 3.0:
        raise Unreachable(f"路上指尖会降到 {low:.0f} mm")
    return out


def swing(a: Pose, b: Pose, gripper: float, speed: float, g0: float | None = None) -> list:
    """高处转移：底座和其他关节同时动。关节直线走会低，就改走指尖直线。
    g0：出发时夹爪的指令。给了就在转的路上把夹爪从 g0 慢慢变到 gripper（12-03 晚实测：第一步夹爪从 10 跳到 60，
    驱动每步只走 2 度，先原地张爪 0.5 s 才开始转）。"""
    try:
        return ramp(ik_tilt(a, gripper if g0 is None else g0), ik_tilt(b, gripper), FAST_DEG * speed)
    except Unreachable:
        return segment(a, b, gripper, MID_MM * speed, MID_DEG * speed)


def joints_now(arm) -> JointAngles:
    """机械臂最后收到的指令，换回关节角（Lab 2 的 joint_to_servo 反过来）。"""
    s = arm.read()
    return JointAngles(*(getattr(s, n) - SERVO_OFFSET[n] for n in ("base", "shoulder", "elbow", "wrist")), s.gripper)


def pose_of(q: JointAngles) -> Pose:
    """关节角 → (底座角, r, z, 倾斜)：ik_tilt 的 q4 = q2 + q3 - 180 + tilt 反过来。"""
    x, y, z = fk(q)
    return Pose(q.base, float(-x * np.sin(np.radians(q.base)) + y * np.cos(np.radians(q.base))), float(z),
                float(q.wrist - (q.shoulder + q.elbow - 180)))


# 待机姿态：上臂竖直、前臂和夹爪几乎竖直，肘和肩几乎不受重力力矩（省电、舵机不发热）。夹爪离纸面约 320 mm
PARK = pose_of(JointAngles(0.0, 0.0, 10.0, 0.0, lab5.GRIPPER_OPEN))


def route(q0: JointAngles, target: Pose, speed: float, gripper: float) -> list:
    """从现在的关节角去 target（高处的姿态）。指尖已经在 HIGH_Z 以上就直接去，不收回；太低就先竖直抬起。"""
    p, out, at = pose_of(q0), [], q0
    if p.z < HIGH_Z - 0.5:
        up = Pose(p.phi, p.r, HIGH_Z, best_tilt(p.phi, [lambda t: (p.r, HIGH_Z)], near=p.tilt))
        out = segment(p, up, q0.gripper, MID_MM * speed, MID_DEG * speed)
        at = out[-1]
    goal = dataclasses.replace(ik_tilt(target, gripper))
    try:
        return out + ramp(at, goal, FAST_DEG * speed)
    except Unreachable:                                    # 直接去会低：先收回再转（旧办法）
        back = ik_tilt(Pose(at.base, *CARRY), gripper)
        turned = ik_tilt(Pose(target.phi, *CARRY), gripper)
        deg = FAST_DEG * speed
        return out + ramp(at, back, deg) + ramp(back, turned, deg) + ramp(turned, goal, deg)


# ---------------------------------------------------------------- 标定：低处指尖的固定偏差
# 12-03 实测：下降时肩落后约 3 到 4 度，指尖偏高 8 到 13 mm、偏外几 mm；原因没查清（齿隙、螺丝或舵机没力）
TIP_ERROR_FILE = OUT / "tip_error.json"
TIP_ERROR = None                  # {"r": [...], "radial": [...], "up": [...], "speed": ...}；None = 不补
# 远处的偏差 {r: (偏外, 偏高)}：标定只能量到 160（再远相机看不到 6 个标记），这两行是 12-03 晚宿舍同一台臂实测的。
# 肩舵机过了约 172 以后下垂变小、指尖还缩回来，所以 180 处是“偏里 2.7、只偏高 4.6”；按 160 的值补会压太低、伸不够（碰掉过球）。
# 用这两行 + 下面的放宽规则，12-03 晚实测 175、179、180（右侧）、185、186.5、186.4 都夹进车斗；194 直接跳过
FAR_ROWS = {170.0: (2.3, 10.6), 180.0: (-2.7, 4.6)}
TIP_GRIP_MIN = 3.5                # 够不到时先把抓球点往指尖挪（球心离指尖从 7 减到这里），球还在爪子中线上；12-03 实测 3.6 mm 夹住了，到指尖（0）没夹住
PULL_IN_MAX = 16.0                # 补偿后够不着时，偏外的补偿最多往回收多少 mm：够不到球心就伸到最远处用指尖去夹（夹球点离指尖约 7 mm）。
                                  # 12-03 实测：186 mm 收 2–2.5 夹住；191 mm 收约 7（爪子中心短约 4 mm）指尖夹住。
                                  # 用户要求再远也伸到最远去试（可能碰掉球）：先用指尖夹（TIP_GRIP_MIN）再往回收，16 ≈ 球心 204，再远才跳过


def load_tip_error(speed: float) -> None:
    """读标定表。表是某个速度量的，速度不同偏差可能不同，所以提醒。"""
    global TIP_ERROR
    TIP_ERROR = None
    if not TIP_ERROR_FILE.exists():
        print("没有标定表（out/tip_error.json）：指尖偏差不补，低处会偏高约 10 mm，先跑 calib")
        return
    TIP_ERROR = json.loads(TIP_ERROR_FILE.read_text(encoding="utf-8"))
    print(f"用 {TIP_ERROR['date']} 的标定：两遍最大差 {TIP_ERROR['spread']:.1f} mm，速度 {TIP_ERROR['speed']:g}")
    far = {r: e for r, e in FAR_ROWS.items() if r > max(TIP_ERROR["r"])}
    if far:                                                   # 表只量到 160：接上远处实测的两行
        TIP_ERROR = dict(TIP_ERROR, r=list(TIP_ERROR["r"]) + list(far),
                         radial=list(TIP_ERROR["radial"]) + [e[0] for e in far.values()],
                         up=list(TIP_ERROR["up"]) + [e[1] for e in far.values()])
    if abs(TIP_ERROR["speed"] - speed) > 0.05:
        print(f"注意：标定时速度是 {TIP_ERROR['speed']:g}，现在是 {speed:g}，偏差可能不一样")


def tip_error_at(r: float) -> tuple:
    """球心半径 r 处指尖的偏差 (偏外, 偏高)，按表插值，表外用最近的一头。"""
    if TIP_ERROR is None:
        return 0.0, 0.0
    return tuple(float(np.interp(r, TIP_ERROR["r"], TIP_ERROR[k])) for k in ("radial", "up"))


def pick_poses(ball, floor: float = FLOOR_Z) -> tuple:
    """夹一个球要经过的三个姿态 (高处, 正上方, 夹的位置) 和倾斜角。指令里已经减掉标定的偏差。"""
    phi, r = polar(ball[0], ball[1])
    er0, eu = tip_error_at(r)
    top = ball[2] + lab5.BALL_R + CLEAR
    d0 = (A4 - lab5.GRIP_POINT[0]) + 2.0
    tries = [(d, 0.0) for d in np.arange(d0, TIP_GRIP_MIN - 0.01, -0.5)]           # 先把抓球点往指尖挪（指尖往上、往回一点）
    tries += [(TIP_GRIP_MIN, pull) for pull in np.arange(0.5, PULL_IN_MAX + 0.01, 0.5)]   # 再不够：偏外的补偿往回收
    for depth, pull in tries:
        er = er0 + pull

        def grasp_at(t):
            a, b = tip_for(r, ball[2], t, depth)
            return a - er, max(b - eu, floor + 0.5)         # 不让修正把指尖压到纸面
        def down_at(f):                                       # 竖直下去那段路上的点（12-04：r 62 两头都行，中间肘超 180）
            return lambda t: (grasp_at(t)[0], grasp_at(t)[1] + f * (top - grasp_at(t)[1]))
        try:
            t = best_tilt(phi, [grasp_at, lambda t: (grasp_at(t)[0], top)] + [down_at(f) for f in (0.25, 0.5, 0.75)])
            break
        except Unreachable:
            continue
    else:
        raise Unreachable(f"球心离底座 {r:.0f} mm：用指尖夹、补偿往回收 {PULL_IN_MAX:g} mm、舵机只留 0.5 度也够不到")
    if depth < d0 or pull > 0:
        print(f"  球 ({ball[0]:.0f}, {ball[1]:.0f}) 离底座 {r:.0f} mm：用指尖夹（球心离指尖 {depth:.1f} mm）" + (f"，补偿再往回收 {pull:.1f} mm" if pull else ""))
    rt, zt = grasp_at(t)
    above, grasp = Pose(phi, rt, top, t), Pose(phi, rt, zt, t)
    for k in range(int(NEAR_MAX / NEAR_STEP) + 1):            # k = 0：正上方的高处（原来的）；够不到就往外挪，斜着下去
        rh = rt + NEAR_STEP * k
        try:
            high = Pose(phi, rh, HIGH_Z, best_tilt(phi, [lambda a: (rh, HIGH_Z)], near=t))
            if k:
                segment(high, above, lab5.GRIPPER_OPEN, MID_MM, MID_DEG)    # 斜着下去的一路都要在舵机范围里
                print(f"  球 ({ball[0]:.0f}, {ball[1]:.0f}) 离底座 {r:.0f} mm：高处姿态往外挪 {NEAR_STEP * k:.0f} mm，斜着下去")
            return high, above, grasp, t
        except Unreachable:
            continue
    raise Unreachable(f"球心离底座 {r:.0f} mm：高处姿态往外挪 {NEAR_MAX:.0f} mm 也下不去")


def pick_moves(ball, speed: float, start: Pose, op: float = PICK_OPEN, floor: float = FLOOR_Z,
               g0: float = lab5.GRIPPER_OPEN) -> tuple:
    """夹一个球的动作表 [(关节角列表, 说明)]，从 start 出发，结束在球的斜上方（球已夹住）。
    op：下去时夹爪开多大；floor：指尖最低多低。夹特殊物品时用全开和 SPECIAL_FLOOR。g0：出发时夹爪的指令。"""
    cl = lab5.GRIP_BALL
    mid, slow = (MID_MM * speed, MID_DEG * speed), (SLOW_MM * speed, SLOW_DEG * speed)
    high, above, grasp, t = pick_poses(ball, floor)
    m = [(swing(start, high, op, speed, g0), "到球的斜上方"),
         (segment(high, above, op, *mid), "到球正上方"),
         (segment(above, grasp, op, *slow, floor), "下到球"),
         ([dataclasses.replace(ik_tilt(grasp, op), gripper=cl)], "合爪"),
         (segment(grasp, above, cl, *mid, floor), "提起"),
         (lift(above, high, cl, speed), "提到高处")]
    return m, high, t


def lift(a: Pose, b: Pose, gripper: float, speed: float) -> list:
    """球已经离开球座后往上抬：关节一起转（ramp），不走指尖直线。12-03 晚：手臂伸直时竖直直线要关节转很快，
    被 MID_DEG 卡住、加密得很慢（r 200 抬 37 mm 要 4.7 s）；关节一起转 0.4 s 左右，指尖水平最多偏约 5 mm。转不了就退回直线。"""
    try:
        return ramp(ik_tilt(a, gripper), ik_tilt(b, gripper), FAST_DEG * speed)
    except Unreachable:
        return segment(a, b, gripper, MID_MM * speed, MID_DEG * speed)


def drop_moves(start: Pose, rim: float, speed: float, release: float = PICK_OPEN) -> tuple:
    """从 start（夹着球）到车斗松爪。转过去时指尖高度不低于边沿上方，不从车斗侧面扫过去。
    release：松爪开到多大。球用 PICK_OPEN（下去夹球就开这么大，够放开；12-03 晚：全开 92→10 要 0.8 s，下一个球还要再收到 60），
    特殊物品不知道多大，用全开。"""
    op, cl = release, lab5.GRIP_BALL
    mid, slow = (MID_MM * speed, MID_DEG * speed), (SLOW_MM * speed, SLOW_DEG * speed)
    phi, r = polar(*DROP_XY)
    ball_z = MAT_Z + rim + DROP_CLEAR + lab5.BALL_R        # 松爪时球心高度
    t = best_tilt(phi, [lambda t: tip_for(r, ball_z, t)])
    rt, zt = tip_for(r, ball_z, t)
    ztravel = max(HIGH_Z, zt + TRAVEL_EXTRA)               # 横移时比松爪点高 TRAVEL_EXTRA，给真机抬升滞后留余量
    over = Pose(phi, rt, ztravel, best_tilt(phi, [lambda a: (rt, ztravel)], near=t))
    drop = Pose(phi, rt, zt, t)
    m = []
    if start.z < ztravel:                                   # 边沿高过 HIGH_Z：先在原地抬够
        for k in range(int(NEAR_MAX / NEAR_STEP) + 1):        # 离底座近：原地抬会挨着肩，边抬边往外挪
            ru = start.r + NEAR_STEP * k
            try:
                up = Pose(start.phi, ru, ztravel, best_tilt(start.phi, [lambda a: (ru, ztravel)], near=start.tilt))
                m.append((lift(start, up, cl, speed), "抬到转移高度" + (f"（往外挪 {NEAR_STEP * k:.0f} mm）" if k else "")))
                break
            except Unreachable:
                continue
        else:
            raise Unreachable(f"抬到转移高度：往外挪 {NEAR_MAX:.0f} mm 也够不到")
        start = up
    m += [(swing(start, over, cl, speed), "到车斗上方"),
          (segment(over, drop, cl, *mid), "到松爪点"),         # 放在中心，不用慢速（12-04 车斗只有 50 宽：球心左右只有约 ±14 mm 余量）
          ([dataclasses.replace(ik_tilt(drop, cl), gripper=op)], "松爪"),
          (segment(drop, over, op, *mid), "离开")]
    return m, over, t


def plan_all(balls, rim: float | None, speed: float, start: Pose) -> list:
    """全部动作先算好再动。远的先夹：相机挂在夹爪外侧，先清掉外圈的球，免得碰到。够不到的球跳过并说明。"""
    moves, at, g = [], start, lab5.GRIPPER_OPEN               # g：现在夹爪的指令（扫描完是全开）
    for b in sorted(balls, key=lambda b: -np.hypot(b[0], b[1])):
        try:
            m, p, t = pick_moves(b, speed, at, g0=g)
            text = f"球 ({b[0]:.0f}, {b[1]:.0f}) 倾斜 {t:.0f} 度"
            gn = lab5.GRIP_BALL
            if rim is not None:
                d, p, td = drop_moves(p, rim, speed)
                m, text, gn = m + d, text + f"，放球倾斜 {td:.0f} 度", PICK_OPEN
        except Unreachable as e:
            print(f"跳过球 ({b[0]:.0f}, {b[1]:.0f})：{e}")
            continue
        print(text)
        moves += m
        at, g = p, gn
    if moves:
        if rim is not None:
            moves.append((swing(at, PARK, lab5.GRIPPER_OPEN, speed, g), "收回到待机"))
        else:                                                 # 只夹不放：手要能托住球，不抬那么高
            moves.append((swing(at, Pose(at.phi, *CARRY), lab5.GRIP_BALL, speed, g), "收回"))
    return moves


def duration(moves) -> float:
    return sum(len(s) * DT + (JAW_WAIT if n in ("合爪", "松爪") else 0.0) for s, n in moves)


def play(arm, steps) -> None:
    """按 DT 一步一步发。用时刻表而不是每步睡 DT，免得发指令和存文件的时间累加。"""
    t0, sim = time.time(), getattr(arm, "sim", True)
    for k, q in enumerate(steps, 1):
        arm.move(joint_to_servo(q))
        wait = t0 + k * DT - time.time()
        if not sim and wait > 0:
            time.sleep(wait)


def execute(arm, moves) -> None:
    for steps, name in moves:
        print("  " + name)
        play(arm, steps)
        if name in ("合爪", "松爪") and not getattr(arm, "sim", True):      # 开合夹爪要等一会
            time.sleep(JAW_WAIT)


# ---------------------------------------------------------------- 找球
def colour_mask(img, lo, hi):
    """只留颜色在范围里的像素，再去小噪点、补小洞。"""
    import cv2
    k = np.ones((5, 5), np.uint8)
    m = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), lo, hi)
    return cv2.morphologyEx(cv2.morphologyEx(m, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k)


def ball_contours(img) -> list:
    """图里像球的黄色块 [(轮廓, (u, v), 半径, 完整?)]：够大、够圆。碰到图边的不完整，圆心不可信。"""
    import cv2
    H, W = img.shape[:2]
    out = []
    for c in cv2.findContours(colour_mask(img, *YELLOW), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        area, length = cv2.contourArea(c), cv2.arcLength(c, True)
        if area < BALL_AREA or 4 * np.pi * area / length ** 2 < BALL_ROUND:
            continue
        x, y, w, h = cv2.boundingRect(c)
        centre, rad = cv2.minEnclosingCircle(c)
        out.append((c, centre, rad, x > 1 and y > 1 and x + w < W - 1 and y + h < H - 1))
    return out


def find_balls(img) -> list:
    """图里所有完整的黄球 (u, v, 半径)。"""
    return [(u, v, r) for _, (u, v), r, whole in ball_contours(img) if whole]


def edge_spots(img, T, K, dist) -> list:
    """贴着图边、只拍到一部分的黄色块，按外接圆心粗算的位置 [(x, y)]（不准，只用来决定往哪补拍）。"""
    import cv2
    from scaffold.camera import ball_position, undistort
    H, W = img.shape[:2]
    out = []
    for c in cv2.findContours(colour_mask(img, *YELLOW), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        x, y, w, h = cv2.boundingRect(c)
        if cv2.contourArea(c) < BALL_AREA or (x > 1 and y > 1 and x + w < W - 1 and y + h < H - 1):
            continue
        (u, v), _ = cv2.minEnclosingCircle(c)
        p = ball_position(T, *undistort(u, v, K, dist), K, BALL_Z)
        out.append((float(p[0]), float(p[1])))
    return out


def vault_contour(img):
    """最大的蓝色块的轮廓，没有则 None。"""
    import cv2
    cs = [c for c in cv2.findContours(colour_mask(img, *BLUE), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
          if cv2.contourArea(c) > VAULT_AREA]
    return max(cs, key=cv2.contourArea) if cs else None


def vault_outline(img, T, K, dist):
    """vault 上沿的外形，Frame B 的 (x, y) 点列，和是否完整（没碰到图边）。没看到则 None。
    碰到图边时只是它露出的部分，中心会偏。"""
    import cv2
    from scaffold.camera import ball_position, undistort
    c = vault_contour(img)
    if c is None:
        return None
    H, W = img.shape[:2]
    x, y, w, h = cv2.boundingRect(c)
    pts = [ball_position(T, *undistort(float(u), float(v), K, dist), K, MAT_Z + VAULT_H)[:2] for u, v in cv2.convexHull(c).reshape(-1, 2)]
    return np.array(pts), x > 1 and y > 1 and x + w < W - 1 and y + h < H - 1


BAD_MARKER_PX = 15.0              # 一个标记的角点和算出的位姿差这么多像素以上，就当认错了剔掉（12-03 晚 id 128 差 207）


def board_pose_clean(img, K, dist, z: float = MAT_Z, need: int = 6):
    """和 markers_2d.board_pose_2d 一样用纸上的标记算相机位姿，但每次剔掉对不上的那个标记再算，直到都对得上
    （或只剩 need 个）。12-03 晚：一个认错的标记把位姿拉偏 151 mm，另一张偏了 22 mm 没被发现。"""
    import cv2
    from app.markers_2d import DICT, MARKERS, marker_corners
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT).detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return None
    keep = [(c, int(i)) for c, i in zip(corners, ids.ravel()) if int(i) in MARKERS]
    if len(keep) < need:
        return None
    while True:
        obj = np.vstack([marker_corners(i, z) for _, i in keep]).astype(np.float64)
        px = np.vstack([c.reshape(-1, 2) for c, _ in keep]).astype(np.float64)
        _, rv, tv = cv2.solvePnP(obj, px, K, dist)
        back, _ = cv2.projectPoints(obj, rv, tv, K, dist)
        err = np.linalg.norm(back.reshape(-1, 2) - px, axis=1).reshape(-1, 4).mean(axis=1)   # 每个标记 4 个角的平均偏差
        worst = int(err.argmax())
        if err[worst] <= BAD_MARKER_PX or len(keep) <= need:
            break
        keep.pop(worst)
    R, _ = cv2.Rodrigues(rv)
    T = np.eye(4); T[:3, :3] = R.T; T[:3, 3] = (-R.T @ tv).ravel()
    return T


def camera_in_B(img, K, dist, q: JointAngles):
    """相机在 Frame B 的位姿：优先用 2D 纸上的标记，看不到 6 个就用关节角（邮件的要求）。"""
    chain = lab5.camera_pose(q)
    T = board_pose_clean(img, K, dist, z=MAT_Z)
    if T is None:
        return chain, "关节角（标记不够 6 个）"
    gap = float(np.linalg.norm(T[:3, 3] - chain[:3, 3]))
    if gap > MAX_POSE_GAP:
        raise NotThere(f"标记算出的相机位置和指令差 {gap:.0f} mm：机械臂没到位，先看电量、有没有卡住")
    return T, f"标记（和关节角差 {gap:.0f} mm）"


def locate(img, K, dist, q: JointAngles) -> tuple:
    """一张图里的球在 Frame B 的位置 [(x, y, z, 离图中心多少像素)]，以及用了哪种相机位姿。"""
    from scaffold.camera import ball_position, undistort
    T, how = camera_in_B(img, K, dist, q)
    out = []
    for u, v, rad in find_balls(img):
        p = ball_position(T, *undistort(u, v, K, dist), K, BALL_Z)
        depth = float((np.linalg.inv(T) @ np.array([*p, 1.0]))[2])
        expect = K[0, 0] * lab5.BALL_R / depth if depth > 0 else 0.0
        if not ON_STAND * expect < rad < 1.5 * expect:     # 太小：不在球座上（掉在纸上）；太大：不是球
            print(f"  忽略：像素 ({u:.0f}, {v:.0f}) 半径 {rad:.0f}，球座上的球应该约 {expect:.0f}")
            continue
        if np.hypot(p[0] - DROP_XY[0], p[1] - DROP_XY[1]) < IN_VAULT:
            print(f"  忽略：球 ({p[0]:.0f}, {p[1]:.0f}) 在车斗里")
            continue
        out.append((float(p[0]), float(p[1]), float(p[2]), float(np.hypot(u - 320, v - 240))))
    return out, how


def merge(found) -> list:
    """同一个球在几个视角里只留离图中心最近的那次（镜头边缘误差大）。"""
    out = []
    for p in sorted(found, key=lambda p: p[3]):
        if all(np.hypot(p[0] - k[0], p[1] - k[1]) > MERGE_MM for k in out):
            out.append(p)
    return [np.array(p[:3]) for p in out]


def save_picture(img, name: str) -> None:
    """路径里有中文时 cv2.imwrite 存不了图（也不报错），所以先编码再用 Python 写文件。"""
    import cv2
    from scaffold.config import OUT
    ok, data = cv2.imencode(".jpg", cv2.rotate(img, cv2.ROTATE_180))
    if ok:
        (OUT / f"{name}.jpg").write_bytes(data.tobytes())


def open_jaws(arm) -> None:
    """先把夹爪张开：合着的夹爪会挡住相机。别的关节不动。"""
    arm.move(dataclasses.replace(arm.read(), gripper=lab5.GRIPPER_OPEN))
    if not getattr(arm, "sim", True):
        time.sleep(0.8)


def scan(arm, cam, K, dist, speed: float = 1.0, seen: dict | None = None) -> list:
    """转 3 个视角找球。seen 给了就把 vault 的外形存进 seen["vault"]（露得最完整的那次）。"""
    import cv2

    def area(o):
        return cv2.contourArea(o[0].astype(np.float32))
    open_jaws(arm)
    found, best, edges = [], None, []
    views = VIEWS if joints_now(arm).base >= 0 else VIEWS[::-1]          # 从近的一头开始
    for k, view in enumerate(views, 1):
        play(arm, route(joints_now(arm), Pose(*view), speed, lab5.GRIPPER_OPEN))
        if not getattr(arm, "sim", True):
            time.sleep(SETTLE)
        q = joints_now(arm)
        for turn in range(3):                                 # 照片还是动的时候拍的，或者标记不够：再拍，最多 3 次
            img = cam.picture(skip=1)
            try:
                got, how = locate(img, K, dist, q)
                if how.startswith("标记"):
                    break
                why = NotThere("标记不够 6 个：相机没对着纸面，机械臂可能没到位")
            except NotThere as e:
                why = e
        else:
            save_picture(img, f"scan_{k}")
            raise why
        T, _ = camera_in_B(img, K, dist, q)
        save_picture(img, f"scan_{k}")
        print(f"视角 {k}（底座 {view[0]:.0f}，拍了 {turn + 1} 次）：相机位姿用{how}，看到 {len(got)} 个球：{[(round(g[0]), round(g[1])) for g in got]}")
        found += got
        edges += edge_spots(img, T, K, dist)
        o = vault_outline(img, T, K, dist)
        if o is not None and (best is None or (o[1], area(o)) > (best[1], area(best))):
            best = o
        if len(merge(found)) >= N_BALLS:                      # 球已经找齐：后面的视角和补拍都不用了
            if k < len(views):
                print(f"已经看到 {N_BALLS} 个球，剩下的视角不拍了")
            edges = []
            break
    # 补拍：只在图边拍到一部分的球（12-03 晚：(-104, 167) 卡在视角 1、2 交界，两张都只拍到半个）。转到它的方向再拍一张
    look = []
    for e in edges:
        if (np.hypot(*e) < 210 and np.hypot(e[0] - DROP_XY[0], e[1] - DROP_XY[1]) > IN_VAULT
                and all(np.hypot(e[0] - f[0], e[1] - f[1]) > 30 for f in found + look)):
            look.append(e)
    for k, e in enumerate(look, len(views) + 1):
        view = Pose(polar(*e)[0], *(SIDE_LOOK if np.hypot(*e) < RELOOK_NEAR else LOOK))
        try:
            play(arm, route(joints_now(arm), view, speed, lab5.GRIPPER_OPEN))
        except Unreachable:
            print(f"补拍 ({e[0]:.0f}, {e[1]:.0f})：转不过去，跳过")
            continue
        if not getattr(arm, "sim", True):
            time.sleep(SETTLE)
        q = joints_now(arm)
        try:
            img = cam.picture(skip=1)
            got, how = locate(img, K, dist, q)
        except NotThere as e2:
            print(f"补拍 ({e[0]:.0f}, {e[1]:.0f})：{e2}")
            continue
        save_picture(img, f"scan_{k}")
        print(f"补拍（底座 {view.phi:.0f}，图边有半个球约在 ({e[0]:.0f}, {e[1]:.0f})）：看到 {len(got)} 个球：{[(round(g[0]), round(g[1])) for g in got]}")
        found += got
    balls = merge(found)
    print("球：", [tuple(np.round(b[:2], 1).tolist()) for b in balls])
    if best is not None:
        mid = np.array(cv2.minAreaRect(best[0].astype(np.float32))[0])
        print(f"vault：露出部分的中心 ({mid[0]:.0f}, {mid[1]:.0f})" + ("" if best[1] else "（没拍全，会偏向里面）"))
        if np.hypot(*(mid - DROP_XY)) > 60:
            print(f"注意：它离放球点 {DROP_XY} 很远，先看看 vault 摆对了没有")
        if seen is not None:
            seen["vault"] = best[0]
    return balls


# ---------------------------------------------------------------- 特殊物品
def find_special(img, K, dist, q: JointAngles) -> list:
    """一张图里像特殊物品的色块 [(x, y, 离图中心多少像素)]：够大、完整、不在车斗里。位置按 SPECIAL_Z 那个高度算。
    不再排除“像球的”色块：比赛的特殊物品和球同色，方块的圆度 0.67 会被 find_balls 当成球（12-03 晚把测试方块染黄复现）。
    这时球都该在车斗里了；万一外面还剩一个球，夹它也是得分。"""
    import cv2
    from scaffold.camera import ball_position, undistort
    T, _ = camera_in_B(img, K, dist, q)
    H, W = img.shape[:2]
    out = []
    for c in cv2.findContours(colour_mask(img, *SPECIAL), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        if cv2.contourArea(c) < SPECIAL_AREA:
            continue
        x, y, w, h = cv2.boundingRect(c)
        if x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1:
            continue                                          # 拍不全，中心不可信
        M = cv2.moments(c)
        u, v = M["m10"] / M["m00"], M["m01"] / M["m00"]
        p = ball_position(T, *undistort(u, v, K, dist), K, SPECIAL_Z)
        if np.hypot(p[0] - DROP_XY[0], p[1] - DROP_XY[1]) < IN_VAULT:
            continue                                          # 已经在车斗里
        out.append((float(p[0]), float(p[1]), float(np.hypot(u - 320, v - 240))))
    return out


def scan_special(arm, cam, K, dist, speed: float = 1.0):
    """转视角找特殊物品，返回 (x, y, SPECIAL_Z)，没有则 None。哪个视角完整看到了就停（find_special 不收碰图边的）。"""
    open_jaws(arm)
    found = []
    views = VIEWS if joints_now(arm).base >= 0 else VIEWS[::-1]
    for k, view in enumerate(views, 1):
        try:
            play(arm, route(joints_now(arm), Pose(*view), speed, lab5.GRIPPER_OPEN))
        except Unreachable:
            print(f"视角 {k}：转不过去，跳过")
            continue
        if not getattr(arm, "sim", True):
            time.sleep(SETTLE)
        q = joints_now(arm)
        got = []
        for _ in range(3):
            img = cam.picture(skip=1)
            try:
                got = find_special(img, K, dist, q)
                break
            except NotThere:
                continue
        save_picture(img, f"special_{k}")
        print(f"视角 {k}（底座 {view[0]:.0f}）：特殊物品 {[(round(g[0]), round(g[1])) for g in got]}")
        found += got
        if got:                                               # 完整看到了：后面的视角不拍了
            break
    if not found:
        return None
    x, y, _ = min(found, key=lambda g: g[2])
    print(f"特殊物品：({x:.0f}, {y:.0f})")
    return np.array([x, y, SPECIAL_Z])


def special_moves(obj, rim: float, speed: float, start: Pose) -> list:
    """夹特殊物品（夹爪全开，指尖可以低到 SPECIAL_FLOOR），放进车斗，回待机。"""
    m, p, _ = pick_moves(obj, speed, start, op=lab5.GRIPPER_OPEN, floor=SPECIAL_FLOOR)
    d, p, _ = drop_moves(p, rim, speed, release=lab5.GRIPPER_OPEN)
    return [(st, "特殊物品：" + n) for st, n in m + d] + [(swing(p, PARK, lab5.GRIPPER_OPEN, speed), "收回到待机")]


# ---------------------------------------------------------------- 赛场标定
def measured_tip(T, q: JointAngles) -> np.ndarray:
    """指尖真实位置 (偏外方向 r, 侧向, 高)。T 是标记算出的相机位姿；相机到指尖的相对位置用 Lab 5 的链算，是固定的。"""
    x = (T @ np.linalg.inv(lab5.camera_pose(q)) @ np.r_[fk(q), 1.0])[:3]
    ph = np.radians(q.base)
    return np.array([-x[0] * np.sin(ph) + x[1] * np.cos(ph), x[0] * np.cos(ph) + x[1] * np.sin(ph), x[2]])


def calib_look(arm, cam, K, dist, ball, speed: float) -> np.ndarray:
    """按比赛夹球的同一条路下到 ball，停住量指尖真实位置，再抬起来。返回 (偏外, 侧向, 偏高)，真实减指令。"""
    from app.markers_2d import board_pose_2d
    op = lab5.GRIPPER_OPEN
    mid, slow = (MID_MM * speed, MID_DEG * speed), (SLOW_MM * speed, SLOW_DEG * speed)
    high, above, grasp, _ = pick_poses(ball)
    play(arm, route(joints_now(arm), high, speed, op))
    play(arm, segment(high, above, op, *mid))
    play(arm, segment(above, grasp, op, *slow))
    if not getattr(arm, "sim", True):
        time.sleep(CALIB_WAIT)
    q = joints_now(arm)
    for _ in range(3):
        T = board_pose_2d(cam.picture(skip=1), K, dist, z=MAT_Z)
        if T is not None:
            break
    play(arm, segment(grasp, above, op, *mid) + segment(above, high, op, *mid))
    if T is None:
        raise NotThere("标记不够 6 个，量不了：这一带要空着，光线够亮")
    cmd = pose_of(q)
    return measured_tip(T, q) - np.array([cmd.r, 0.0, cmd.z])


def calib(arm, cam, K, dist, speed: float) -> None:
    """正前方 (x = 0) 从 r 105 到 160 下去量指尖偏差，每个半径 CALIB_REPEAT 遍，存表；再按表补着下去一遍，看剩多少。"""
    global TIP_ERROR
    from scaffold.camera import ball_position, undistort
    TIP_ERROR = None
    open_jaws(arm)
    play(arm, route(joints_now(arm), Pose(0.0, *LOOK), speed, lab5.GRIPPER_OPEN))
    if not getattr(arm, "sim", True):
        time.sleep(SETTLE)
    img = cam.picture(skip=1)
    T, _ = camera_in_B(img, K, dist, joints_now(arm))
    for u, w, _ in find_balls(img):
        p = ball_position(T, *undistort(u, w, K, dist), K, BALL_Z)
        if abs(p[0]) < 40 and p[1] < 185:
            raise SystemExit(f"正前方有球 ({p[0]:.0f}, {p[1]:.0f})：先拿开，标定要空着 x = 0 一带")
    balls = [np.array([0.0, r, BALL_Z]) for r in CALIB_R]
    rows = []
    for b in balls:
        e = [calib_look(arm, cam, K, dist, b, speed) for _ in range(CALIB_REPEAT)]
        rows.append(e)
        print(f"r {b[1]:.0f}：" + "；".join(f"偏外 {x[0]:+.1f} 侧 {x[1]:+.1f} 偏高 {x[2]:+.1f}" for x in e))
    mean = np.array([np.mean(e, axis=0) for e in rows])
    spread = float(max(np.ptp([x[[0, 2]] for x in e], axis=0).max() for e in rows))
    table = {"date": time.strftime("%Y-%m-%d %H:%M"), "speed": speed, "spread": spread, "r": list(CALIB_R),
             "radial": mean[:, 0].tolist(), "up": mean[:, 2].tolist(), "side": mean[:, 1].tolist()}
    best = None
    for k in range(1, CALIB_ROUNDS + 1):                     # 补了指令会变，偏差也跟着变一点：补了再量，剩的再加进表里
        TIP_ERROR = table
        print(f"第 {k} 轮，补偿后再下去一遍：")
        left = []
        for b in balls:
            x = calib_look(arm, cam, K, dist, b, speed)
            er, eu = tip_error_at(b[1])      # 指令里减掉了 er、eu，所以“真实 - 指令”再减一次才是离想要的位置差多少
            left.append((float(x[0] - er), float(x[2] - eu)))
            print(f"r {b[1]:.0f}：还偏外 {left[-1][0]:+.1f}，还偏高 {left[-1][1]:+.1f}")
        worst = max(max(abs(a), abs(c)) for a, c in left)
        if best is None or worst < best[0]:
            best = (worst, dict(table, left=left))
        if worst <= CALIB_GOOD:
            break
        table = dict(table, radial=[a + l[0] for a, l in zip(table["radial"], left)],
                     up=[a + l[1] for a, l in zip(table["up"], left)])
    worst, TIP_ERROR = best
    TIP_ERROR_FILE.write_text(json.dumps(TIP_ERROR), encoding="utf-8")
    print(f"已存 {TIP_ERROR_FILE}：两遍最大差 {spread:.1f} mm，补偿后最大还剩 {worst:.1f} mm")
    if spread > CALIB_WARN or worst > CALIB_WARN:
        print(f"注意：超过 {CALIB_WARN:g} mm，这个表不太靠得住（查肩关节松不松、电量），正式比赛前先拿一个球试")


# ---------------------------------------------------------------- 自检
class _Recorder:
    sim = True

    def __init__(self):
        self.sent = []

    def move(self, s):
        self.sent.append(s)


def selftest() -> None:
    global TIP_ERROR
    TIP_ERROR = None
    ok = True

    def check(name, good, info=""):
        nonlocal ok
        ok &= bool(good)
        print(("pass  " if good else "FAIL  ") + name + (f"：{info}" if info else ""))

    # 1 逆解：代回 Lab 2 的 fk
    worst = 0.0
    for p in (Pose(0, 110, 60, 20), Pose(30, 150, 60, 30), Pose(-40, 130, 40, 20), Pose(-31, 175, 60, 50)):
        want = np.array([-p.r * np.sin(np.radians(p.phi)), p.r * np.cos(np.radians(p.phi)), p.z])
        worst = max(worst, float(np.abs(fk(ik_tilt(p, 10)) - want).max()))
    check("ik_tilt 代回 fk", worst < 0.01, f"最大差 {worst:.4f} mm")
    # 2 竖直时和 Lab 5 的 grasp_tips 一致
    g = lab5.grasp_tips(np.array([0.0, 105.0, BALL_Z]))
    r, z = tip_for(105.0, BALL_Z, 0.0)
    check("tilt = 0 时和 grasp_tips 一致（AIM、RADIAL_AIM 都是 0 时）", np.allclose((r, z), (g[1] - lab5.AIM[1] + RADIAL_AIM, g[2] - lab5.AIM[2]), atol=0.01))
    # 3 扫描视角都在范围里
    ms = [margin(ik_tilt(Pose(*v), 10)) for v in VIEWS]
    check("扫描视角的舵机余量", min(ms) >= 5, f"最小 {min(ms):.1f} 度")
    # 4 整套动作：每条指令都在范围内，指尖不低于 FLOOR_Z
    balls = [np.array([x, y, BALL_Z]) for x, y in ((0, 100), (60, 110), (-100, 100))]
    start = PARK
    moves = plan_all(balls, 50.0, 1.0, start)
    arm = _Recorder()
    execute_quiet = [q for s, _ in moves for q in s]
    for q in execute_quiet:
        arm.move(joint_to_servo(q))
    check("三个球的整套动作都在舵机范围内", all(within_limits(s) for s in arm.sent) and len([1 for _, n in moves if n == "松爪"]) == 3, f"{len(arm.sent)} 步")
    check("指尖最低点", min(fk(q)[2] for q in execute_quiet) >= FLOOR_Z, f"{min(fk(q)[2] for q in execute_quiet):.1f} mm")
    jump = max(abs(x - y) for a, b in zip(execute_quiet, execute_quiet[1:]) if a.gripper == b.gripper
               for x, y in zip(dataclasses.astuple(a), dataclasses.astuple(b)))
    check("相邻两步最大关节跳变 < 2 度", jump < 2, f"{jump:.1f} 度")
    print(f"info  预计动作时间 {duration(moves):.0f} s（speed 1，不含扫描）")
    print("all checks pass" if ok else "有 FAIL")


# ---------------------------------------------------------------- 主程序
def typed_balls(pairs) -> list:
    return [np.array([x, y, BALL_Z]) for x, y in pairs]


def main() -> None:
    global VAULT_H
    ap = argparse.ArgumentParser(description="2D 项目：扫描、夹球、放进车斗")
    ap.add_argument("mode", choices=("test", "plan", "scan", "pick", "run", "calib"))
    ap.add_argument("--ball", nargs=2, type=float, action="append", metavar=("X", "Y"), help="手输球心位置，代替扫描；几个球就写几次")
    ap.add_argument("--rim", type=float, help="车斗边沿到纸面的高度 mm（run 和 plan 要）")
    ap.add_argument("--speed", type=float, default=1.0, help="0.1 到 1")
    ap.add_argument("--special", action="store_true", help="run：3 个球放完后，等特殊物品摆好（按 Enter），再扫一遍夹它")
    ap.add_argument("--window", action="store_true", help="开实时画面窗口，用窗口里的按钮扫描 / 夹 / 全部跑（能按停）")
    a = ap.parse_args()
    if a.mode == "test":
        selftest()
        return
    if not 0.1 <= a.speed <= 1.0:
        raise SystemExit("--speed 要在 0.1 到 1 之间")
    if a.mode == "calib" and (a.ball or a.window):
        raise SystemExit("calib 不用 --ball 和 --window")
    if a.mode in ("run", "plan") and a.rim is None:
        raise SystemExit("先量车斗边沿到纸面的高度，再加 --rim")
    start = PARK
    if a.mode in ("run", "pick", "plan") and not a.window:
        load_tip_error(a.speed)
    if a.mode == "plan":
        if not a.ball:
            raise SystemExit("plan 要用 --ball 给位置")
        moves = plan_all(typed_balls(a.ball), a.rim, a.speed, start)
        for s, n in moves:
            print(f"  {n}: {len(s)} 步，终点舵机 {np.round(list(joint_to_servo(s[-1]).as_dict().values()), 1).tolist()}")
        print(f"预计 {duration(moves):.0f} s")
        return
    if a.rim is not None:
        VAULT_H = a.rim
    if a.window:
        from app.click_2d import open_window
        open_window(a.speed, a.rim)
        return
    cam = K = dist = None
    if not a.ball or a.mode == "scan":
        from scaffold.camera import Camera, load_lens
        K, dist = load_lens()
        cam = Camera()                                       # 先开相机：它启动可能让机械臂板子重启（Lab 5）
    arm = Arm()
    try:
        input("手离开机械臂，按 Enter 开始 ")
        lab5.move_joints(arm, ik_tilt(start, lab5.GRIPPER_OPEN), seconds=4.0)
        if a.mode == "calib":
            calib(arm, cam, K, dist, a.speed)
            play(arm, route(joints_now(arm), PARK, a.speed, lab5.GRIPPER_OPEN))
            return
        balls = typed_balls(a.ball) if a.ball and a.mode != "scan" else scan(arm, cam, K, dist, a.speed)
        if a.mode == "scan":
            play(arm, route(joints_now(arm), PARK, a.speed, lab5.GRIPPER_OPEN))
            return
        start = pose_of(joints_now(arm))                      # 从现在的姿态出发，不先收回
        if not balls:
            raise SystemExit("没有找到球")
        if a.mode == "pick":
            balls = sorted(balls, key=lambda b: -np.hypot(b[0], b[1]))[:1]
        moves = plan_all(balls, a.rim if a.mode == "run" else None, a.speed, start)
        if not moves:
            raise SystemExit("没有够得到的球")
        print(f"预计动作 {duration(moves):.0f} s")
        execute(arm, moves)
        if a.mode == "run" and a.special:
            input("特殊物品摆好后按 Enter ")
            obj = scan_special(arm, cam, K, dist, a.speed)
            if obj is None:
                print("没找到特殊物品")
                play(arm, route(joints_now(arm), PARK, a.speed, lab5.GRIPPER_OPEN))
            else:
                execute(arm, special_moves(obj, a.rim, a.speed, pose_of(joints_now(arm))))
        if a.mode == "pick":
            lab5.release(arm, moves[-1][0][-1])
    except (NotThere, Unreachable) as e:
        raise SystemExit(str(e))
    finally:
        if cam is not None:
            cam.close()
        arm.close()


if __name__ == "__main__":
    main()
