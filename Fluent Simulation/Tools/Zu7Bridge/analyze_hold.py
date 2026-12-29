"""只读分析 Zu7 跟随 CSV。时间以每次按键的首个 EDG 跟随帧为零点。"""
import csv
from itertools import groupby
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.distance import cdist
from scipy.spatial.transform import Rotation


PERIOD_MS = 8
REFERENCE_LAG = 120  # 20:20:27 记录中重复的 0.96 s 波形
REPORT_MIN_MS = 500  # 只筛选日志展示片段，包含 21:04 的两次短停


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


def apparent_lag(frame, cmd, tcp):
    """在同一组反馈帧上比较不同延迟的 XYZ 误差。仅用于对比整段运动。"""
    offsets = np.arange(0, 64)
    # Use the last issued command across missed frames. Do not interpolate
    # feedback or join commands from separate clutches.
    query = frame[frame >= offsets[-1]]
    if not len(query) or np.max(np.ptp(cmd, axis=0)) < 1e-6:
        return
    measured = tcp[np.searchsorted(frame, query)]
    mse = []
    for offset in offsets:
        ref = cmd[np.searchsorted(frame, query-offset, side="right")-1]
        mse.append(np.mean(np.sum((ref-measured)**2, axis=1)))
    best = int(np.argmin(mse))
    if best == offsets[-1]:
        print("  最佳对齐落在搜索边界，滞后未定")
    else:
        print(f"  指令至 EDG 反馈的整段表观滞后 {best*PERIOD_MS} ms，"
              f"对齐后 XYZ 均方根误差 {np.sqrt(mse[best]):.3f} mm")


def correlation(x, y):
    if len(x) < 2 or min(np.std(x), np.std(y)) < 1e-9:
        return "—"
    return f"{np.corrcoef(x, y)[0, 1]:.4f}"


def stop_response(frame, cmd, tcp, start, end):
    # An exponentially converging XYZ command can reach bit-for-bit equality
    # long after motion stops. These bands are analysis only, in mm.
    goal = cmd[start, :3]
    away = np.flatnonzero(np.linalg.norm(cmd[:start, :3]-goal, axis=1) > .1)
    if not len(away):
        return
    arrival = away[-1]+1
    error = np.linalg.norm(tcp[arrival:end+1]-goal, axis=1)
    outside = np.flatnonzero(error > 1.0)
    if not len(outside):
        result = "记录内始终在 1 mm 内"
    elif outside[-1] == len(error)-1:
        result = "本段结束时仍超过 1 mm"
    else:
        ms = (frame[arrival+outside[-1]+1]-frame[arrival])*PERIOD_MS
        result = f"约 {ms} ms 后持续在 1 mm 内"
    print(f"    XYZ 指令进入终点 0.1 mm 内后，反馈最大偏差 {error.max():.3f} mm，{result}")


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
    elif frame[0] != 0:
        print("    有效记录不足两个 0.96 s 周期，仅比较摆幅")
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


def analyze(path):
    print(path.name)
    with path.open(encoding="utf-8-sig", newline="") as src:
        rows = []
        for r in csv.reader(src):
            if len(r) >= 10 and r[1] == "servo_move_use_carte_NLF":
                print("  NLF 返回码", r[3], "参数", *r[4:10])
            if len(r) >= 29 and r[1] == "follow":
                rows.append(r)
    if not rows:
        print("  未找到同时含 XYZ、姿态指令的跟随数据")
        return
    for clutch, group in groupby(rows, key=lambda r: r[5]):
        g = list(group)
        print(f"  按键 #{clutch}，{len(g)} 帧")
        stamp = np.array([int(r[19])*10**9+int(r[20]) for r in g], dtype=np.int64)
        frame = np.rint((stamp-stamp[0])/(PERIOD_MS*10**6)).astype(np.int64)
        count = np.array([int(r[21]) for r in g])
        if np.any(np.diff(frame) <= 0) or np.any((np.diff(frame)-np.diff(count)) % 256):
            print("  EDG 帧号与时间戳不一致，跳过该段")
            continue
        tcp = np.array([r[10:13] for r in g], float)
        cmd = np.array([r[16:19]+r[26:29] for r in g], float)
        command_stats(cmd, np.array([int(r[3]) for r in g]))
        joints = None
        if all(len(r) >= 44 for r in g):
            joints = np.array([r[32:44] for r in g], float)
        else:
            print("  缺少同帧关节数据，无法核对关节响应")
        apparent_lag(frame, cmd[:, :3], tcp)
        changes = np.flatnonzero(np.any(np.diff(cmd, axis=0) != 0, axis=1))+1
        for ix in np.split(np.arange(len(g)), changes):
            if (frame[ix[-1]]-frame[ix[0]])*PERIOD_MS >= REPORT_MIN_MS:
                hold(frame[ix], tcp[ix], None if joints is None else joints[ix])
                stop_response(frame, cmd, tcp, ix[0], ix[-1])


if __name__ == "__main__":
    for name in sys.argv[1:]:
        analyze(Path(name))
