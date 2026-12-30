"""只读分析 Zu7 跟随 CSV。时间以每次按键的首个 EDG 跟随帧为零点。"""
import csv
from itertools import groupby
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.distance import cdist, pdist
from scipy.spatial.transform import Rotation
from analyze_touch import tone_rms


PERIOD_MS = 8
REFERENCE_LAG = 120  # 20:20:27 记录中重复的 0.96 s 波形
REPORT_MIN_MS = 500  # 只筛选日志展示片段，包含 21:04 的两次短停
URDF = Path(__file__).resolve().parents[3] / "JAZK Zu7/Assets/JAKA_Zu7/jaka_zu7_visual.urdf"
# Model geometry only. Link_6 -> BladeEdgeTip, including the blade eccentricity.
# Never use this CAD offset as a calibrated tool in the motion controller.
MODEL_TIP_MM = (0.0, 2.3589842, 177.7)


def model_flange(joint_deg):
    """Forward kinematics in Link_0. No assumption about a configured TCP."""
    model = ET.parse(URDF)
    position = np.zeros((len(joint_deg), 3))
    rotation = Rotation.identity(len(joint_deg))
    for index in range(6):
        joint = model.find(f"./joint[@name='joint_{index+1}']")
        if (joint is None or joint.get("type") != "revolute" or
                joint.find("parent").get("link") != f"Link_{index}" or
                joint.find("child").get("link") != f"Link_{index+1}"):
            raise ValueError("URDF 与 Zu7 六轴关节链不一致")
        origin = joint.find("origin")
        xyz = np.fromstring(origin.get("xyz"), sep=" ")
        rpy = np.fromstring(origin.get("rpy"), sep=" ")
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        position += rotation.apply(xyz*1000)
        turn = Rotation.from_rotvec(np.radians(joint_deg[:, index, None])*axis)
        rotation = rotation*Rotation.from_euler("xyz", rpy)*turn
    return position, rotation


def model_positions(joint_deg):
    """Preserve the two-position interface for previous analysis scripts."""
    position, rotation = model_flange(joint_deg)
    return position, position + rotation.apply(MODEL_TIP_MM)


def orientation_stats(frame, turn, cmd, pose):
    """Compare rotations from one grip. Unity already maps the relative pen into base axes."""
    if not np.all(np.isfinite(turn)) or np.any(np.abs(np.linalg.norm(turn, axis=1)-1) > .001):
        print("  缺少有效的手柄四元数，跳过姿态对比")
        return
    hand = Rotation.from_quat(turn)
    sent = Rotation.from_euler("xyz", cmd[:, 3:])
    actual = Rotation.from_euler("xyz", pose[:, 3:])
    # First command is the measured robot attitude at engagement. The pen
    # reference is the Unity button edge, which can precede the first EDG frame.
    target = hand*sent[0]
    print("  同一次按键下，按三维旋转夹角比较姿态，含死区和延迟")
    for name, a, b in (("笔 → 指令", target, sent), ("指令 → 回报", sent, actual),
                       ("笔 → 回报", target, actual)):
        angle = np.degrees((a*b.inv()).magnitude())
        print(f"    {name}　中位 {np.median(angle):.2f}°，P95 {np.percentile(angle,95):.2f}°，"
              f"最大 {angle.max():.2f}°，末帧 {angle[-1]:.2f}°")
    # Compare like-for-like spans, without amplifying repeated Unity samples
    # into large single-tick speed spikes or interpolating lost feedback.
    lag = 12
    _, a, b = np.intersect1d(frame+lag, frame, return_indices=True)
    if len(a):
        for name, rot in (("笔", hand), ("指令", sent), ("回报", actual)):
            speed = np.degrees((rot[b]*rot[a].inv()).magnitude())*1000/(lag*PERIOD_MS)
            print(f"    {name} {lag*PERIOD_MS} ms 净转角速度 P95 / 峰值 "
                  f"{np.percentile(speed,95):.1f} / {speed.max():.1f} °/s")


def rotation_drift(frame, cmd, tcp, flange, blade):
    # XYZ can stay fixed through a commanded turn. Six-axis holds miss this case.
    changes = np.flatnonzero(np.any(np.diff(cmd[:, :3], axis=0) != 0, axis=1))+1
    for ix in np.split(np.arange(len(frame)), changes):
        if (frame[ix[-1]]-frame[ix[0]])*PERIOD_MS < REPORT_MIN_MS:
            continue
        turn = Rotation.from_euler("xyz", cmd[ix, 3:])
        angle = np.degrees((turn*turn[0].inv()).magnitude()).max()
        if angle < 1.0:
            continue
        print(f"  XYZ 指令固定 {frame[ix[0]]*.008:.3f}–{frame[ix[-1]]*.008:.3f} s，"
              f"{len(ix)} 帧，姿态指令相对起点最多变化 {angle:.2f}°")
        for label, points in (("回报点", tcp), ("模型法兰", flange), ("模型刀尖", blade)):
            radius = np.linalg.norm(points[ix]-points[ix[0]], axis=1).max()
            print(f"    {label}距自身起点最远 {radius:.3f} mm")


def blade_hold(frame, tcp, blade):
    elapsed = (frame-frame[0])*PERIOD_MS
    if elapsed[-1] < 2000:
        return
    keep = (elapsed >= 1000) & (elapsed < 2000)
    if keep.sum() < .9*(1000//PERIOD_MS):
        print("    固定后 [1, 2) s 缺帧超过 10%，跳过刀尖对比")
        return
    for label, points in (("回报点", tcp[keep]), ("模型刀尖", blade[keep])):
        rms = np.linalg.norm(points.std(axis=0))
        print(f"    固定后 [1, 2) s，{len(points)} 帧，{label}三维去均值 RMS {rms:.4f} mm，"
              f"空间跨度 {pdist(points).max():.4f} mm")


def command_stats(cmd, seq):
    """Compare target increments at the nominal EDG step, independent of feedback."""
    if len(cmd) < 3:
        return
    dt = PERIOD_MS / 1000
    repeated = np.diff(seq) == 0
    rot = Rotation.from_euler("xyz", cmd[:, 3:])
    turns = (rot[1:] * rot[:-1].inv()).as_rotvec()
    angular = np.linalg.norm(np.diff(np.degrees(turns), axis=0), axis=1) / dt**2
    linear = np.linalg.norm(np.diff(cmd[:, :3], n=2, axis=0), axis=1) / dt**2
    near_repeat = repeated[1:] | repeated[:-1]
    spikes = angular > 3500  # 同 21:04 图中极端突变的统计口径
    print(f"  按 {PERIOD_MS} ms 步长计算指令差分，非实机加速度。"
          f"重复读取 Unity 帧 {repeated.sum()}/{len(repeated)} 次")
    print(f"    姿态角加速度 P95 / 峰值 {np.percentile(angular,95):.1f} / "
          f"{angular.max():.1f} °/s²，超过 3500 °/s² 的 {spikes.sum()} 个窗口中"
          f"有 {(spikes & near_repeat).sum()} 个含重复帧")
    print(f"    XYZ 加速度 P95 / 峰值 {np.percentile(linear,95):.1f} / "
          f"{linear.max():.1f} mm/s²")


def best_lag(frame, source, measured, *, angular=False, sampled=False, limit=63):
    """Return (best shift in ms, RMS) for one grip, not transport latency.

    A command persists until the next send. For two sampled streams, use
    only timestamps with a real observation at every candidate offset.
    Quaternion absolute dot products remove the sign ambiguity.
    """
    idx = np.flatnonzero(frame-frame[0] >= limit) if len(frame) else np.array([], int)
    if sampled:
        idx = idx[frame[idx]-frame[idx-limit] == limit]
    if len(idx) < 16 or np.max(np.ptp(source, axis=0)) < 1e-6:
        return None
    observed = measured[idx]
    mse = []
    for offset in range(limit+1):
        before = idx-offset if sampled else np.searchsorted(frame, frame[idx]-offset, "right")-1
        ref = source[before]
        if angular:
            dots = np.abs(np.einsum('ij,ij->i', ref, observed))
            error = np.degrees(2*np.arccos(np.minimum(1., dots)))
            mse.append(np.mean(error**2))
        else:
            mse.append(np.mean(np.sum((ref-observed)**2, axis=1)))
    best = int(np.argmin(mse))
    if best == limit or np.ptp(mse) < 1e-12:
        return None
    return best*PERIOD_MS, np.sqrt(mse[best])


def first_response(frame, source, observed, threshold=1e-5):
    """Detect the very first numerical change from a flat initial baseline."""
    a = np.flatnonzero(np.linalg.norm(source-source[0], axis=1) > threshold)
    b = np.flatnonzero(np.linalg.norm(observed-observed[0], axis=1) > threshold)
    if not len(a) or not len(b) or a[0] < 4 or b[0] < a[0]:
        return None
    if frame[b[0]]-frame[a[0]-1] != b[0]-a[0]+1:
        return None
    return (frame[b[0]]-frame[a[0]])*PERIOD_MS


def lag_report(frame, cmd, pose, fk):
    def show(name, a, b, angular=False, sampled=False):
        result = best_lag(frame, a, b, angular=angular, sampled=sampled,
                          limit=15 if sampled else 63)
        if result is not None:
            print(f"    {name}　{result[0]} ms，平移时间轴后 RMS {result[1]:.3f}"
                  f"{'°' if angular else ' mm'}")
        else:
            print(f"    {name}　未定（变化或样本不足，或最优点在搜索边界）")

    sent = Rotation.from_euler("xyz", cmd[:, 3:])
    cart = Rotation.from_euler("xyz", pose[:, 3:])
    for label, a, b in [("XYZ", cmd[:, :3], pose[:, :3]),
                        ("姿态", np.degrees((sent*sent[0].inv()).as_rotvec()),
                         np.degrees((cart*cart[0].inv()).as_rotvec()))]:
        ms = first_response(frame, a, b)
        if ms is not None:
            print(f"  {label} 首次数值变化相隔 {ms} ms（指令到 EDG 回报，不代表机械起动时间）")
    print("  整段最佳时间对齐，包含规划和动态响应，不能当作固定通信延迟")
    show("XYZ 指令 → EDG 笛卡尔", cmd[:, :3], pose[:, :3])
    show("姿态指令 → EDG 笛卡尔", sent.as_quat(), cart.as_quat(), True)
    if fk is not None:
        position, rotation = fk
        show("XYZ 指令 → 关节反算法兰", cmd[:, :3], position)
        show("姿态指令 → 关节反算法兰", sent.as_quat(), rotation.as_quat(), True)
        show("EDG 位置 → 关节反算法兰", pose[:, :3], position, sampled=True)
        show("EDG 姿态 → 关节反算法兰", cart.as_quat(), rotation.as_quat(), True, True)


def held_jerk(frame, cmd, pose, *, angular=False):
    """After 400 ms of identical commands, take 3rd differences on 4 adjacent ticks.

    The unit of observation is one axis of one stencil. The initial stationary
    pose before the first command change is excluded. Do not fill missing frames.
    """
    if len(frame) < 4:
        return np.empty((0, 3))
    changed = np.r_[False, np.any(cmd[1:] != cmd[:-1], axis=1)]
    start = np.maximum.accumulate(np.arange(len(frame))*changed)
    valid = ((frame[3:]-frame[:-3] == 3) & (start[3:] != 0) &
             ((frame[:-3]-frame[start[3:]])*PERIOD_MS >= 400))
    x = np.degrees(np.unwrap(pose[:, 3:6], axis=0)) if angular else pose[:, :3]
    return np.diff(x, n=3, axis=0)[valid]/(PERIOD_MS/1000)**3


def matching_count(values, limit):
    """Match nonzero lobes only. A truly flat report should score zero."""
    v = np.abs(values)
    return int(np.count_nonzero((v > .1) & ((abs(v-limit) <= .1) | (abs(v-limit/2) <= .1))))


def nlf_report(frame, cmd, pose, config):
    if not config:
        return
    # Separate the demand at the controller input from its Cartesian report.
    # Use only contiguous EDG periods, not the PC's irregular wall-clock timing.
    if len(config) == 6 or config[6] == 0:
        angles = np.degrees(np.unwrap(cmd[:, 3:6], axis=0))
        for order, limit, name in [(2, config[4], "角加速度"), (3, config[5], "角加加速度")]:
            mask = frame[order:]-frame[:-order] == order
            if not mask.any() or limit <= 0:
                continue
            delta = np.diff(angles, n=order, axis=0)[mask]/(PERIOD_MS/1000)**order
            over = (np.abs(delta) > limit+.1).any(axis=1)
            print(f"  8 ms 指令差分，至少一项 RPY {name}需求超过 {limit:g} 的窗口 "
                  f"{over.sum()}/{len(over)} ({over.mean():.1%})，非实测关节运动")
    for angular, label, limit in [(False, "XYZ", config[2]), (True, "RPY", config[5])]:
        if angular and len(config) > 6 and config[6] != 0:
            continue  # No Euler-component comparison for quaternion NLF.
        values = held_jerk(frame, cmd, pose, angular=angular)
        if not values.size or limit <= 0:
            continue
        count = matching_count(values, limit)
        zeros = np.count_nonzero(abs(values) <= .1)
        print(f"  固定指令满 400 ms 后 {label} 回报三阶差分，"
              f"绝对值匹配 {limit:g} 或 {limit/2:g} 的轴样本 "
              f"{count}/{values.size} ({count/values.size:.1%})，近零 {zeros}，容差 0.1")


def hold_peak(frame, points):
    """Dominant vector peak. Keep true timestamps for gaps and report 1/T."""
    use = (frame-frame[0])*PERIOD_MS >= 400
    t = frame[use]*PERIOD_MS/1000
    if len(t) < 2 or t[-1]-t[0] < 1. or len(t)*PERIOD_MS/1000 < .9*(t[-1]-t[0]):
        return None
    t = t-t[0]
    y = points[use]-points[use].mean(axis=0)
    if np.max(np.abs(y)) < 1e-7:
        return None
    freq = np.arange(max(.6, 1/t[-1]), 32.01, .02)
    weighted = y*np.hanning(len(t))[:, None]
    power = np.empty(len(freq))
    for i in range(0, len(freq), 64):
        transform = np.exp(-2j*np.pi*np.outer(freq[i:i+64], t)) @ weighted
        power[i:i+64] = np.sum(abs(transform)**2, axis=1)
    return freq[np.argmax(power)], 1/t[-1]


def correlation(x, y):
    if len(x) < 2 or min(np.std(x), np.std(y)) < 1e-9:
        return "—"
    return f"{np.corrcoef(x, y)[0, 1]:.4f}"


def within_band(frame, error, radius):
    """Only claim persistence up to the last observation in this window."""
    outside = np.flatnonzero(error > radius)
    if not len(outside):
        return "全窗在范围内"
    if outside[-1] == len(error)-1:
        return "窗末仍在范围外"
    return f"{(frame[outside[-1]+1]-frame[0])*PERIOD_MS} ms 后保持至窗末"


def braking_demand(frame, cmd, pose, i, j):
    """Use controller time, excluding all derivative stencils crossing a missing tick."""
    if i < 2 or frame[i]-frame[i-2] != 2:
        return
    start = max(0, np.searchsorted(frame,frame[i]-12))
    stop = j+1
    f = frame[start:stop]
    dt = PERIOD_MS/1000
    rpy = np.degrees(np.unwrap(pose[start:stop,3:6],axis=0))
    target = np.degrees(np.unwrap(cmd[start:stop,3:6],axis=0))
    n = i-start
    if n < 2:
        return
    def rate(x):
        return (x[n]-x[n-2])/(2*dt)
    axis = int(np.argmax(abs(rate(rpy))))
    def peaks(x):
        values=[]
        for order in (2,3):
            valid = (f[order:]-f[:-order] == order)
            if not valid.any():
                return None
            values.append(np.max(np.abs(np.diff(x[:,axis],n=order)[valid]))/dt**order)
        return values
    a,b = peaks(target),peaks(rpy)
    if a is None or b is None:
        return
    print(f"    近停前 16 ms 回报最快分量 {'RPY'[axis]}，指令 / EDG "
          f"{rate(target)[axis]:.2f} / {rate(rpy)[axis]:.2f} °/s。前 96 至后 400 ms 连续拍，"
          f"角加速度峰值 {a[0]:.1f} / {b[0]:.1f} °/s²，角加加速度峰值 "
          f"{a[1]:.1f} / {b[1]:.1f} °/s³（欧拉分量差分）")


def fixed_chain(frame, raw, tcp, flange=None, blade=None):
    """Called only with a bitwise stationary six-axis target, after a move."""
    keep = (frame-frame[0])*PERIOD_MS >= 400
    f = frame[keep]
    if len(f)<2 or f[-1]-f[0]<125 or len(f)<.9*(f[-1]-f[0]+1):
        return
    def amplitude(points):
        x = tone_rms(f*.008,points[keep])
        return "未定" if x is None else f"{x:.4f}"
    info = f"映射笔位置 {amplitude(raw)}，指令 0，EDG {amplitude(tcp)}"
    if blade is not None:
        info += f"，模型刀尖 {amplitude(blade)}"
    print(f"    六维指令恒定 400 ms 后，5.2 Hz 拟合 RMS (mm)　{info}")
    if flange is None:
        return
    candidates=[]
    for shift in range(-12,13):
        _,a,b = np.intersect1d(f+shift,f,return_indices=True)
        if len(a)<.8*len(f):
            continue
        x,y = tcp[keep][a],flange[keep][b]
        x,y = x-x.mean(axis=0),y-y.mean(axis=0)
        denom = np.linalg.norm(x)*np.linalg.norm(y)
        if denom>1e-10:
            candidates.append((np.sum(x*y)/denom,shift))
    if candidates:
        r,shift = max(candidates)
        if abs(shift)<12:
            print(f"    恒定段 EDG 位置与关节反算法兰波动最大相关 {r:.3f}，"
                  f"法兰相对 EDG 的最佳时移 {shift*PERIOD_MS:+d} ms（仅相关性）")


def rotation_pauses(frame, turn, cmd, pose, gain=None):
    """Report observed excursion from each channel's own start, not path length."""
    if not np.isfinite(turn).all() or np.any(abs(np.linalg.norm(turn, axis=1)-1) > .001):
        return
    pen = Rotation.from_quat(turn)
    sent = Rotation.from_euler("xyz", cmd[:, 3:])
    cart = Rotation.from_euler("xyz", pose[:, 3:])
    def excursion(series, start, end, ref):
        return np.degrees((series[start:end+1]*series[ref].inv()).magnitude()).max()
    window = 400 // PERIOD_MS
    previous = np.searchsorted(frame, frame-window)
    following = np.searchsorted(frame, frame+window)
    prior = np.degrees((pen*pen[previous].inv()).magnitude())
    end = -1
    results = []
    for i in np.flatnonzero(prior >= 3.):
        if i <= end:
            continue
        b, j = previous[i], following[i]
        if j >= len(frame):
            break
        if (frame[i]-frame[b] < window-1 or frame[j]-frame[i] > window+4 or
                excursion(pen, i, j, i) > .5 or excursion(sent, b, i, i) < .3):
            continue
        end = j
        values = [excursion(a,i,j,i) for a in (pen,sent,cart)]
        results.append(values)
        missing = frame[j]-frame[i]-(j-i)
        note = f"，缺 {missing} 拍，仅计已采样点" if missing else ""
        if gain is not None:
            note += f"，起点倍率 {gain[i]:.2f}"
        print(f"  姿态近停 {frame[i]*.008:.3f} s，后约 400 ms 最大转角 "
              f"笔 {values[0]:.3f}°，指令 {values[1]:.3f}°，EDG 回报 {values[2]:.3f}°{note}")
        print(f"    近停起点指令与回报已相差 {np.degrees((sent[i]*cart[i].inv()).magnitude()):.3f}°")
        braking_demand(frame,cmd,pose,i,j)
    if results:
        med = np.median(results, axis=0)
        print(f"  姿态近停 {len(results)} 段（前约 400 ms 笔净转 ≥3°，后约 400 ms ≤0.5°）"
              f"　余转中位数：指令 {med[1]:.3f}°，EDG 回报 {med[2]:.3f}°")


def translation_pauses(frame, raw, cmd, tcp):
    """Find pauses of mapped hand XYZ even while the orientation is changing."""
    steps = 400 // PERIOD_MS
    i = np.searchsorted(frame, steps)
    while i+steps < len(frame):
        j = i+steps
        # Require an uninterrupted 400 ms observation, preceded by translation.
        prev = np.searchsorted(frame, frame[i]-steps)
        if (frame[i]-frame[prev] < steps-1 or frame[j]-frame[i] != steps or
                np.linalg.norm(raw[i]-raw[prev]) <= 1.0 or
                np.max(np.linalg.norm(raw[i:j+1]-raw[i], axis=1)) > .3):
            i += 1
            continue
        win = slice(i, j+1)
        speed = np.linalg.norm(cmd[i, :3]-cmd[prev, :3])*1000/((frame[i]-frame[prev])*PERIOD_MS)
        turn = Rotation.from_euler("xyz", cmd[win, 3:])
        angle = np.degrees((turn*turn[0].inv()).magnitude()).max()
        gap = np.linalg.norm(tcp[i]-cmd[i, :3])
        goal = cmd[j, :3]
        print(f"  手柄 XYZ 近停 {frame[i]*.008:.3f}–{frame[j]*.008:.3f} s，"
              f"停前指令弦速 {speed:.1f} mm/s，起点跟随误差 {gap:.3f} mm，"
              f"窗内姿态指令相对起点最大变化 {angle:.2f}°")
        for label, points, radius in (("指令", cmd[win, :3], .1), ("反馈", tcp[win], 1.0)):
            travel = np.linalg.norm(points-points[0], axis=1).max()
            error = np.linalg.norm(points-goal, axis=1)
            print(f"    {label}距自身起点最远 {travel:.3f} mm，距窗末指令 ≤{radius:g} mm，"
                  f"{within_band(frame[win], error, radius)}")
        i = j+1


def stop_response(frame, cmd, tcp, start, end):
    # An exponentially converging XYZ command can reach bit-for-bit equality
    # long after motion stops. These bands are analysis only, in mm.
    goal = cmd[start, :3]
    away = np.flatnonzero(np.linalg.norm(cmd[:start, :3]-goal, axis=1) > .1)
    if not len(away):
        return
    arrival = away[-1]+1
    error = np.linalg.norm(tcp[arrival:end+1]-goal, axis=1)
    result = within_band(frame[arrival:end+1], error, 1.0)
    print(f"    XYZ 指令进入终点 0.1 mm 内后，反馈最大偏差 {error.max():.3f} mm，"
          f"反馈距终点 ≤1 mm，{result}")


def steady_response(frame, pose, goal):
    """Use the same post-settling window for every sufficiently long hold."""
    elapsed = (frame-frame[0])*PERIOD_MS
    if elapsed[-1] < 2500:
        return
    keep = (elapsed >= 1000) & (elapsed < 2500)
    expected = len(range(1000, 2500, PERIOD_MS))
    if keep.sum() < .9*expected:
        print(f"    固定后 1–2.5 s 仅 {keep.sum()}/{expected} 帧，不作定量对比")
        return
    xyz = pose[keep, :3]
    rms = np.sqrt(np.mean(np.sum((xyz-xyz.mean(axis=0))**2, axis=1)))
    error = np.linalg.norm(xyz-goal[:3], axis=1)
    delta = Rotation.from_euler("xyz", pose[keep, 3:])*Rotation.from_euler("xyz", goal[3:]).inv()
    print(f"    固定后 [1, 2.5) s，{len(xyz)}/{expected} 帧，三维去均值 RMS {rms:.4f} mm，"
          f"距指令 P95 {np.percentile(error,95):.4f} mm，"
          f"姿态误差 P95 {np.percentile(np.degrees(delta.magnitude()),95):.4f}°")


def repeated_axes(frame, tcp):
    """Look for repeated values on the controller clock, without filling gaps."""
    tail = frame >= max(frame[0]+125, (frame[0]+frame[-1])/2)
    f, xyz = frame[tail], tcp[tail]
    if len(f) < 18:
        return
    pending = np.ptp(xyz, axis=0) > 1e-5
    span = f[-1]-f[0]+1
    # Shortest match per moving axis, with at least two cycles in the tail.
    for lag in range(2, min(125, span//2)+1):
        if not pending.any():
            break
        _, a, b = np.intersect1d(f+lag, f, return_indices=True)
        if len(a) < max(16, .8*(span-lag)):
            continue
        matched = np.abs(xyz[a]-xyz[b]) <= 1e-7
        for axis in np.flatnonzero(pending & (matched.mean(axis=0) >= .95)):
            values = xyz[a[matched[:, axis]], axis]
            if np.ptp(values) > 1e-5:
                print(f"    {'XYZ'[axis]} 后段相隔 {lag*PERIOD_MS} ms 时，"
                      f"{len(values)}/{len(a)} 对反馈数值重复，容差 1e-7 mm")
                pending[axis] = False


def hold(frame, tcp, joints):
    # Pair using frame numbers, not CSV row offsets. Controller feedback may
    # skip samples. The reference lag is a comparison, not a period estimator.
    _, i, j = np.intersect1d(frame+REFERENCE_LAG, frame, return_indices=True)
    span = np.ptp(tcp, axis=0)
    duration = (frame[-1]-frame[0])*PERIOD_MS
    # The largest distance between two measured 3D positions need not be the
    # diagonal of the axis-aligned box. Limit temporary storage on long holds.
    diameter = max(cdist(tcp[i:i+128], tcp[:i+128]).max() for i in range(0,len(tcp),128))
    phase = "起始静止" if frame[0] == 0 else "运动后恒定指令"
    print(f"  {phase} {frame[0]*.008:.3f}–{frame[-1]*.008:.3f} s，{len(frame)} 帧，"
          f"空间跨度 {diameter:.3f} mm，"
          f"XYZ 峰峰值 {span.round(6)} mm")
    if duration >= 2*REFERENCE_LAG*PERIOD_MS and len(i) >= REFERENCE_LAG:
        print(f"    相隔 0.96 s 的 {len(i)} 对反馈，XYZ 相关系数",
              *(correlation(x[i], x[j]) for x in tcp.T))
    if duration >= 1000:
        repeated_axes(frame, tcp)
    # Allow the initial response to settle, then look for sustained motion.
    late = frame >= frame[0]+50
    if late.sum() < 2:
        return
    print("    去掉前 0.4 s 后 XYZ 峰峰值", np.ptp(tcp[late], axis=0).round(6), "mm")
    if duration >= 1000:
        print("    最后 1 s 的 XYZ 峰峰值", np.ptp(tcp[frame >= frame[-1]-125], axis=0).round(6), "mm")
    if joints is None:
        return
    q = np.unwrap(joints[late, :6], period=360, axis=0)
    dq = joints[late, 6:12]
    delta = np.diff(frame[late]) == 1
    print("    J1–J6 峰峰值 (°)", np.ptp(q, axis=0).round(5))
    print("    J1–J6 速度均方根 (°/s)", np.sqrt(np.mean(dq**2, axis=0)).round(5))
    _, a, b = np.intersect1d(frame[late]+REFERENCE_LAG, frame[late], return_indices=True)
    if len(a) >= REFERENCE_LAG:
        print("    相隔 0.96 s 的关节角相关系数", *(correlation(y[a], y[b]) for y in q.T))
        print("    相隔 0.96 s 的关节速度相关系数", *(correlation(y[a], y[b]) for y in dq.T))
    axis = np.ptp(tcp[late], axis=0).argmax()
    x = tcp[late, axis]
    print(f"    {'XYZ'[axis]} 与各关节角的同步相关系数", *(correlation(x, y) for y in q.T))
    if delta.sum() >= 2:
        speed = np.diff(q, axis=0)[delta] / .008
        feedback = ((dq[1:] + dq[:-1]) / 2)[delta]
        print("    关节角差分与回传速度的相关系数",
              *(correlation(x, y) for x, y in zip(speed.T, feedback.T)))


def release_report(last, event, samples):
    """Compare against the last issued target, never the next grip's anchor."""
    if event is None:
        return
    command = np.array(last[16:19]+last[26:29], float)
    before = np.array(last[10:16], float)
    age = (int(event[4])-int(event[6]))/10000 if event[6] else None
    edge = f"Unity 松键帧到 Bridge 处理 {age:.1f} ms，" if age is not None else ""
    print(f"  松键 #{event[3]}　{edge}退出调用至返回约 {float(event[2]):.1f} ms（不是停稳时间）")
    if not samples:
        print("    缺少退出后的 EDG 反馈，无法判断余程")
        return
    after = np.array([r[7:13] for r in samples], float)
    timing = np.array([float(r[2]) for r in samples])
    if (not np.isfinite(after).all() or not np.isfinite(timing).all() or
            timing[0] < 0 or np.any(np.diff(timing) < 0)):
        print("    退出后记录无效，跳过余程分析")
        return
    def relative(origin, path):
        xyz = np.linalg.norm(path[:, :3]-origin[:3], axis=1)
        turn = Rotation.from_euler("xyz", path[:, 3:])*Rotation.from_euler("xyz", origin[3:]).inv()
        return xyz, np.degrees(turn.magnitude())

    movement, turn = relative(before, after)
    gap, error = relative(command, np.vstack([before, after]))
    print(f"    自处理松键起 {timing[0]:.1f}–{timing[-1]:.1f} ms 有 {len(samples)} 帧。"
          "退出调用期间没有连续采样，不能据此给出精确制动距离")
    print(f"    相对最后发令前的回报，后续最大位移 {movement.max():.3f} mm，"
          f"最大转角 {turn.max():.3f}°")
    print(f"    距最后指令的偏差（末次发令前 → 观察末帧） "
          f"{gap[0]:.3f} → {gap[-1]:.3f} mm，{error[0]:.3f} → {error[-1]:.3f}°")


def ab_report(events):
    """Report finished passes individually. Compare only a complete ordered pair."""
    import nlf_trial as trial
    groups={}
    selected=None
    restore=False
    active=None
    result={}
    completed=set()
    for r in events:
        tag=r[1]
        if tag.startswith("servo_move_use_") or tag=="servo_speed_foresight":
            selected=tag if r[3]=="0" else None
            if active=="B" and selected=="servo_move_use_carte_NLF":
                restore=True
        elif tag=="ab_prep":
            print(f"  {r[3]} · 伺服前接收 EDG {float(r[2]):.0f} ms · "
                  f"EDG 与 SDK 起点差 {float(r[7]):.4f} mm / {float(r[8]):.4f}°")
        elif tag=="ab_filter_sync":
            print(f"  {r[3]} · 切换滤波 {float(r[2]):.1f} ms · 核对状态并取得新帧 {float(r[4]):.1f} ms · "
                  f"EDG 计数 {r[7]} → {r[10]}")
        elif tag=="ab_servo":
            print(f"  {r[3]} · 静止段已发 {r[4]} 点 · is_in_servomove={r[5]}")
        elif tag=="ab_timing" and r[6]!="slow":
            names=("上次发令","记录入队","上轮收尾","等待新帧","定时等待","首轮心跳检查",
                   "读取 EDG","镜像与阶段状态","轨迹检查","发令前心跳检查")
            state="未发" if r[6]=="unsent" else "已调用 SDK，返回超时"
            print(f"  {r[3]} · {r[5]} 第 {int(r[4])+1} 点{state} · 间隔 {r[2]} ms · "
                  f"反馈年龄 {r[7]} ms · 本次发令 {r[8]} ms · 重复帧 {r[9]}")
            print("  各环节墙钟耗时 (ms)"," / ".join(f"{k} {v}" for k,v in zip(names,r[10:20])))
        elif tag=="ab_fault":
            print(f"  {r[3]} · {r[5]} 索引 {r[4]} 未发 · 最匹配已发目标距今 {float(r[2]):.1f} ms · "
                  f"位置差 {float(r[33]):.3f} mm / 姿态差 {float(r[34]):.3f}° / 最大关节差 {float(r[35]):.3f}°")
        elif tag=="ab_start":
            name=r[3]
            expected="servo_move_use_carte_NLF" if name=="A" else "servo_move_use_none_filter"
            if (active is not None or name!=("A" if not groups else "B") or name in groups or
                    r[4]!=trial.DIGEST or selected!=expected or tuple(r[17:19])!=("0","0")):
                print("  起点记录、实验顺序、轨迹版本、滤波选择或坐标系不匹配，跳过对比")
                return
            active=name
            groups[name]=(np.array(r[5:11],float),[])
        elif tag=="ab_point":
            if r[3]!=active or len(r)<34:
                print("  分组或点记录异常，停止对比")
                return
            groups[active][1].append(r)
        elif tag=="ab_complete":
            if (active!=r[3] or int(r[4])!=trial.N or r[5]!=trial.DIGEST or
                    len(groups[active][1])!=trial.N):
                print("  轨迹不完整，停止对比")
                return
            completed.add(active)
            active=None
    pair=completed=={"A","B"} and restore
    if not pair:
        if active and groups[active][1]:
            anchor,points=groups[active]
            last=points[-1]
            cmd=np.asarray(last[9:12],float)-anchor[:3]
            tcp=np.asarray(last[15:18],float)-anchor[:3]
            print(f"  {active} · 已发 {len(points)} 点 · 末段 {last[5]} · 相对起点 XYZ (mm) "
                  f"末条指令 {cmd.round(3)}，该指令发出前的反馈 {tcp.round(3)}")
        print("  未得到完整 A/B 对照或缺少 NLF 恢复成功记录，不作因果判断")
    else:
        ref=groups["A"][0]
        other=groups["B"][0]
        turn=Rotation.from_euler("xyz",other[3:])*Rotation.from_euler("xyz",ref[3:]).inv()
        print(f"  A/B 起点差 {np.linalg.norm(other[:3]-ref[:3]):.4f} mm / {np.degrees(turn.magnitude()):.4f}°")
        if np.linalg.norm(other[:3]-ref[:3])>.3 or np.degrees(turn.magnitude())>.1:
            print("  起点偏差过大，不做配对")
            return
    for name,(anchor,points) in groups.items():
        if name not in completed:
            continue
        cmd=np.array([r[9:15] for r in points],float)
        if (any(int(r[4])!=i or r[5]!=trial.POINTS[i][0] for i,r in enumerate(points))
                or not np.allclose(cmd,trial.targets(anchor),rtol=0,atol=1e-10)):
            print("  实发指令未匹配标准轨迹，停止对比")
            return
        pose=np.array([r[15:21] for r in points],float)
        q=np.array([r[21:27] for r in points],float)
        times=np.array([int(r[6])*10**9+int(r[7]) for r in points],dtype=np.int64)
        t=(times-times[0])*1e-9
        frame=np.rint(t/.008).astype(np.int64)
        count=np.array([int(r[8]) for r in points])
        interval=np.array([float(r[2]) for r in points[1:]])
        if np.any(np.diff(frame)<=0) or np.any((np.diff(frame)-np.diff(count))%256):
            print("  EDG 时间戳与计数不一致，停止对比")
            return
        print(f"  {name} · {len(points)} 点 · 实际跨度 {t[-1]:.3f} s · EDG 缺 {frame[-1]+1-len(t)} 拍 · "
              f"发令间隔 P50/P95/最大值 {np.percentile(interval,[50,95,100]).round(2)} ms")
        spans=np.ptp(pose[:,[2,1,4]],axis=0)
        spans[2]=np.degrees(np.ptp(np.unwrap(pose[:,4])))
        print("  EDG 上下 / 左右 / 俯仰全程跨度 (mm, mm, °)",spans.round(3))
        if not np.all(np.isfinite(spans)) or (spans<np.asarray(trial.EXTENTS)).any() or np.max(np.ptp(q,axis=0))<.01:
            print("  未观察到足够的实机动作，不能把不动当作消抖成功")
            return
        lag_report(frame,cmd,pose,None)
        data={}
        peaks=[]
        for label,_,start,end,_ in trial.LEGS:
            # Measurement is obtained before issuing this point. Work in controller time.
            ids=np.arange(start,end)
            elapsed=t[ids]-t[start]
            dominant=hold_peak(frame[ids],pose[ids,:3])
            if dominant is not None:
                peaks.append(f"{label} {dominant[0]:.2f}")
            late=ids[(elapsed>=.4-1e-6)&(elapsed<2.9-1e-6)]
            if len(late)<2 or np.max(np.diff(t[late]))>.08:
                print("  反馈不连续，跳过",label)
                continue
            xy=pose[late,:3]
            att=Rotation.from_euler("xyz",pose[late,3:])
            angles=np.degrees((att*att[0].inv()).as_rotvec())
            joint=np.unwrap(q[late],period=360.,axis=0)
            def peak(x):
                amplitudes=[tone_rms(t[late],x,hz) for hz in np.arange(4.5,5.51,.05)]
                return max(amplitudes) if None not in amplitudes else np.nan
            early=ids[elapsed<.4]
            shift=np.max(np.linalg.norm(pose[early,:3]-pose[start,:3],axis=1))
            rotation=Rotation.from_euler("xyz",pose[early,3:])
            extra=np.degrees((rotation*rotation[0].inv()).magnitude()).max()
            data[label]=[shift,extra,pdist(xy).max(),peak(xy),peak(angles),peak(joint)]
        result[name]=data
        if peaks:
            print(f"  {name} · 固定 400 ms 后至段末 EDG 位置主峰 (Hz，约 0.4 Hz 分辨率) · "+" / ".join(peaks))
        if not pair:
            print(f"  {name} 单组 · 前 400 ms 余移 mm / 余转 ° · 后段 TCP 跨度 mm / 4.5–5.5 Hz 最大拟合 RMS mm")
            for label,values in data.items():
                print(" ",label," ".join(f"{v:.5f}" for v in values[:4]))
    if not pair:
        return
    print("  已核对相对轨迹 · 固定后 0.4–2.9 s · 列内 A → B")
    print("  段  前 400 ms 余移 mm / 余转 ° | 后段 TCP 跨度 mm | 4.5–5.5 Hz 最大拟合 RMS（TCP mm / 姿态 ° / 六关节合成 °）")
    for label,_ in trial.STOPS:
        if all(label in result[g] for g in ("A","B")):
            print(" ",label," | ".join(f"{x:.5f} → {y:.5f}" for x,y in zip(result["A"][label],result["B"][label])))
    print("  参考真实发令间隔、缺帧和起点差判断可比性。接口成功不等于已独立验证控制器内部状态。")


def with_reference(path,events):
    """Load exactly the completed A named by this fresh B. Never join B fragments."""
    import re
    import nlf_reference
    import nlf_trial
    refs=[r for r in events if r[1]=="ab_reference"]
    if not refs:
        return events
    if len(refs)!=1 or len(refs[0])!=7:
        raise ValueError("A 引用缺失或重复")
    _,_,_,group,name,sha,digest=refs[0]
    if (group!="B" or digest!=nlf_trial.DIGEST or
            not re.fullmatch(r"\d{8}_\d{6}_align_\d+\.csv",name) or name==path.name):
        raise ValueError("A 引用文件或轨迹版本无效")
    ref=nlf_reference.load(path.parent/name,None,sha)
    if any(r[1]=="ab_complete" and r[3]=="B" for r in events):
        restored=[r for r in events if r[1]=="servo_move_use_carte_NLF"]
        if len(restored)!=1 or restored[0][3:]!=ref.events[0][3:]:
            raise ValueError("本次 B 恢复参数与所选 A 不符")
    print(f"  跨会话对照 · A {name} · B {path.name} · 注意两次的调度、日志写入方式与缺帧差异")
    return ref.events+events


def analyze(path):
    print(path.name)
    frames = None
    nlf = None
    releases = {}
    tails = {}
    experiment = []
    with path.open(encoding="utf-8-sig", newline="") as src:
        rows = []
        for r in csv.reader(src):
            if len(r) < 2:
                continue
            if r[1].startswith(("ab_", "servo_move_use_")) or r[1]=="servo_speed_foresight":
                experiment.append(r)
            if len(r) >= 8 and r[1] == "follow_release":
                releases[r[3]] = r
                tails[r[3]] = []
            if len(r) >= 25 and r[1] == "release_pose" and r[3] in releases:
                tails[r[3]].append(r)
            if len(r) >= 6 and r[1] == "frame_ids":
                frames = tuple(r[4:6])
                print(f"  RobotStatus 工具 {frames[0]}，用户坐标系 {frames[1]}")
            if len(r) >= 11 and r[1] == "frame_pose":
                print(f"  {r[3]} {r[4]}，XYZ mm / RPY rad", *r[5:11])
            if r[1].startswith("servo_move_use_") or r[1] == "servo_speed_foresight":
                nlf = None
                if len(r) >= 10 and r[1] == "servo_move_use_carte_NLF" and r[3] == "0":
                    nlf = tuple(map(float, r[4:11]))
                    print("  NLF 返回码", r[3], "参数", *r[4:11])
            if len(r) >= 29 and r[1] == "follow":
                rows.append((frames, nlf, r))
    if any(r[1].startswith("ab_") for r in experiment):
        try:
            ab_report(with_reference(path,experiment))
        except ValueError as ex:
            print("  对照数据校验失败，跳过配对 ·",ex)
        return
    if not rows:
        print("  未找到同时含 XYZ、姿态指令的跟随数据")
        return
    for (ids, config, clutch), group in groupby(rows, key=lambda row: (row[0], row[1], row[2][5])):
        g = [r for _, _, r in group]
        print(f"  按键 #{clutch}，{len(g)} 帧")
        if ids is None:
            print("  未记录生效坐标系，以下回报点与模型的距离假设回报采用基座坐标")
        else:
            print(f"  最近一次状态包的工具号 {ids[0]}，用户坐标系 {ids[1]}")
        stamp = np.array([int(r[19])*10**9+int(r[20]) for r in g], dtype=np.int64)
        frame = np.rint((stamp-stamp[0])/(PERIOD_MS*10**6)).astype(np.int64)
        count = np.array([int(r[21]) for r in g])
        if np.any(np.diff(frame) <= 0) or np.any((np.diff(frame)-np.diff(count)) % 256):
            print("  EDG 帧号与时间戳不一致，跳过该段")
            continue
        raw = np.array([r[7:10] for r in g], float)
        pose = np.array([r[10:16] for r in g], float)
        tcp = pose[:, :3]
        cmd = np.array([r[16:19]+r[26:29] for r in g], float)
        turn = np.array([r[22:26] for r in g], float)
        orientation_stats(frame, turn, cmd, pose)
        command_stats(cmd, np.array([int(r[3]) for r in g]))
        joints = None
        blade = None
        fk = None
        if all(len(r) >= 44 for r in g):
            joints = np.array([r[32:44] for r in g], float)
            if URDF.is_file():
                flange, rotation = model_flange(joints[:, :6])
                blade = flange+rotation.apply(MODEL_TIP_MM)
                if ids == ("0", "0") or ids is None:
                    fk = flange, rotation
                    if ids is None:
                        print("  工具与用户坐标系未知，法兰时间对齐仅在二者均为 0 时可解释")
                print("  刀尖按同帧关节角和装配模型估算，未独立测量")
                if ids is None or ids[1] == "0":
                    for label, points in (("法兰", flange), ("刀尖", blade)):
                        distance = np.linalg.norm(tcp-points, axis=1)
                        print(f"    回报点距模型{label}中位数 {np.median(distance):.3f} mm")
                rotation_drift(frame, cmd, tcp, flange, blade)
            else:
                print(f"  缺少 {URDF.name}，跳过刀尖估算")
        else:
            print("  缺少同帧关节数据，无法核对关节响应")
        lag_report(frame, cmd, pose, fk)
        nlf_report(frame, cmd, pose, config)
        release_report(g[-1], releases.get(clutch), tails.get(clutch, []))
        gain = np.array([r[44] for r in g], float) if all(len(r) >= 45 for r in g) else None
        rotation_pauses(frame, turn, cmd, pose, gain)
        translation_pauses(frame, raw, cmd, tcp)
        changes = np.flatnonzero(np.any(np.diff(cmd, axis=0) != 0, axis=1))+1
        for ix in np.split(np.arange(len(g)), changes):
            if (frame[ix[-1]]-frame[ix[0]])*PERIOD_MS >= REPORT_MIN_MS:
                hold(frame[ix], tcp[ix], None if joints is None else joints[ix])
                if ix[0] != 0:
                    fixed_chain(frame[ix],raw[ix],tcp[ix],fk[0][ix] if fk is not None else None,
                                blade[ix] if blade is not None else None)
                    peak = hold_peak(frame[ix], tcp[ix])
                    if peak is not None:
                        print(f"    固定 400 ms 后 EDG 位置主峰约 {peak[0]:.1f} Hz，"
                              f"频率分辨率约 {peak[1]:.2f} Hz，不能据此判断机械共振")
                    steady_response(frame[ix], pose[ix], cmd[ix[0]])
                    if blade is not None:
                        blade_hold(frame[ix], tcp[ix], blade[ix])
                stop_response(frame, cmd, tcp, ix[0], ix[-1])


if __name__ == "__main__":
    for name in sys.argv[1:]:
        analyze(Path(name))
