"""Analyse a Unity Touch capture without loading jkrc or opening a device."""
import csv
from itertools import groupby
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[3] / "JAZK Zu7/TouchMeasurements"
STILL = {"free": "松键", "held": "按键", "slide_stop": "平移停",
         "back_stop": "平移回中", "tilt_stop": "倾斜停", "turn_stop": "回正停",
         "released": "松键后", "legacy": "旧静止记录"}


def tone_rms(t, xyz, hz=5.2):
    """Fit drift + one sinusoid at the actual timestamps, with no resampling."""
    t = np.asarray(t, float) - t[0]
    if len(t) < 12 or t[-1] < 1 or np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > .08:
        return None
    phase = 2*np.pi*hz*t
    x = np.column_stack((np.ones(len(t)), t, np.cos(phase), np.sin(phase)))
    weights = np.sqrt(np.gradient(t))[:, None]
    coef = np.linalg.lstsq(x*weights, xyz*weights, rcond=None)[0]
    return float(np.linalg.norm(coef[2:])/np.sqrt(2))


def report_interval(t, xyz, quats):
    rot = Rotation.from_quat(quats)
    rv = np.degrees((rot*rot[0].inv()).as_rotvec())
    def metrics(x, unit):
        radius = np.linalg.norm(x-x.mean(axis=0), axis=1)
        tone = tone_rms(t,x)
        label = "采样不足或缺帧" if tone is None else f"{tone:.4f}"
        design = np.column_stack((np.ones(len(t)), t-t[0]))
        residual = x-design@np.linalg.lstsq(design,x,rcond=None)[0]
        drift_removed = np.sqrt(np.mean(np.sum(residual**2,axis=1)))
        return (f"RMS {np.sqrt(np.mean(radius**2)):.4f} {unit}，去线性趋势 {drift_removed:.4f}，"
                f"P95 {np.percentile(radius,95):.4f}，5.2 Hz 拟合 RMS {label}")
    print("  位置",metrics(xyz,"mm"))
    print("  姿态",metrics(rv,"°"))


def step_rms(t, xyz, quats):
    # Last available input at each 8 ms tick, never interpolate a future sample.
    instants = np.arange(t[0], t[-1], .008)
    ix = np.searchsorted(t, instants, "right")-1
    usable = np.diff(t[ix]) <= .016
    if not usable.any():
        return np.full(2, np.nan)
    dr = Rotation.from_quat(quats[ix])
    angles = np.degrees((dr[1:]*dr[:-1].inv()).magnitude())
    displacement = np.linalg.norm(np.diff(xyz[ix],axis=0),axis=1)
    return np.sqrt(np.mean(np.array([displacement,angles])[:,usable]**2,axis=1))


def analyze(path):
    with path.open(encoding="utf-8-sig", newline="") as src:
        rows = list(csv.DictReader(src))
    if len(rows) < 2:
        print(path.name, "样本不足")
        return
    t = np.array([float(r["elapsed_s"]) for r in rows])
    def columns(fields):
        return np.array([[float(r[key]) for key in fields] for r in rows])
    xyz = columns(["raw_x_mm","raw_y_mm","raw_z_mm"])
    q = columns(["raw_qx","raw_qy","raw_qz","raw_qw"])
    valid = np.array([r.get("valid","1") == "1" for r in rows])
    valid &= np.isfinite(xyz).all(axis=1) & (abs(np.linalg.norm(q,axis=1)-1) < .001)
    comparing = "stream_qw" in rows[0]
    if comparing:
        filtered = columns(["stream_x_mm","stream_y_mm","stream_z_mm"])
        fq = columns(["stream_qx","stream_qy","stream_qz","stream_qw"])
        if not np.isfinite(filtered[valid]).all() or not np.all(abs(np.linalg.norm(fq[valid],axis=1)-1)<.001):
            raise ValueError("滤波数据无效")
    dt = np.diff(t)*1000
    dup = ((xyz[1:] == xyz[:-1]).all(axis=1) & (q[1:] == q[:-1]).all(axis=1)
           & valid[1:] & valid[:-1])
    print(f"{path.name}　{len(t)} 帧，{t[-1]-t[0]:.3f} s，读取间隔中位 / P95 / 最大 "
          f"{np.median(dt):.3f} / {np.percentile(dt,95):.3f} / {dt.max():.3f} ms，"
          f"无效 {np.sum(~valid)}，相邻读数完全相同 {dup.mean():.1%}")
    if "read_ms" in rows[0]:
        cost = columns(["read_ms"])
        print(f"读取 Touch 耗时 P95 {np.percentile(cost,95):.3f} ms，最大 {cost.max():.3f} ms")
    if comparing and valid.any():
        offset = np.linalg.norm(filtered[valid]-xyz[valid],axis=1)
        error = np.degrees((Rotation.from_quat(fq[valid])*Rotation.from_quat(q[valid]).inv()).magnitude())
        print(f"整段原始与滤波最大同步偏差 {offset.max():.5f} mm / {error.max():.5f}°")
    if "pen" in rows[0]:
        pen = columns(["pen"])[:,0].astype(bool)
        for j in np.flatnonzero(np.diff(pen))+1:
            edges = np.flatnonzero(valid & (abs(t-t[j])<=.2))
            if not len(edges):
                continue
            lo,hi=edges[0],edges[-1]
            edge_rotation=Rotation.from_quat(q[[lo,hi]])
            angle=np.degrees((edge_rotation[1]*edge_rotation[0].inv()).magnitude())
            print(f"笔键{'按下' if pen[j] else '松开'} {t[j]:.3f} s，"
                  f"[{t[lo]:.3f}, {t[hi]:.3f}] s 两端差 "
                  f"{np.linalg.norm(xyz[hi]-xyz[lo]):.3f} mm / {angle:.3f}°")
        if pen[-1]:
            print("结束时笔键仍为按下")
    print("静止段统计相对均值的波动。引导采样略去各停顿前 0.8 秒，保留停手过渡原始数据。")
    for name, group in groupby(range(len(rows)), lambda i: rows[i].get("phase","legacy")):
        ix = np.fromiter(group, dtype=int)
        good = ix[valid[ix]]
        if not len(good):
            print(name,"无有效数据")
            continue
        if name not in STILL:
            if name not in ("ready","press","release"):
                rot = Rotation.from_quat(q[good])
                angle = np.degrees((rot*rot[0].inv()).magnitude())
                dist = np.linalg.norm(xyz[good]-xyz[good[0]],axis=1)
                print(f"{name}　相对起点最大位移 {dist.max():.2f} mm，最大转角 {angle.max():.2f}°")
                if "local_signed" in rows[0]:
                    end=rows[good[-1]]
                    axis=np.array([float(end["axis_"+k]) for k in "xyz"])
                    print(f"  本段设备正方向 {axis.round(3)}，沿轴末值 {float(end['local_signed']):+.2f}，"
                          f"轴外偏差 {float(end['off_axis']):.2f} {'°' if name in ('tilt','upright') else 'mm'}")
            continue
        if name != "legacy":
            if "phase_s" in rows[0]:
                elapsed=np.array([float(rows[i]["phase_s"]) for i in good])
                # A key mismatch restarts the on-screen hold timer.
                reset=np.flatnonzero(np.diff(elapsed)<0)
                offset=reset[-1]+1 if len(reset) else 0
                good=good[offset:][elapsed[offset:]>=.8]
            else:
                good = good[t[good]-t[ix[0]] >= .8]
            expect = "0" if name in ("free","released") else "1"
            ok = np.array([rows[i]["pen"] == expect and rows[i]["space"] == "0" for i in good],bool)
            if not ok.all():
                print(f"{STILL[name]}　{np.sum(~ok)} 帧按键与提示不一致，仅计最长连续有效段")
            good = good[ok]
        if len(good) < 2:
            print(STILL[name],"有效数据不足")
            continue
        cut = (np.diff(good)!=1) | (np.diff(t[good])<=0) | (np.diff(t[good])>.08)
        good = max(np.split(good,np.flatnonzero(cut)+1),key=lambda a:t[a[-1]]-t[a[0]])
        print(f"{STILL[name]}　{t[good[0]]:.3f}–{t[good[-1]]:.3f} s，{len(good)} 帧")
        if t[good[-1]]-t[good[0]] < 1:
            print("  连续数据不足 1 s，不作估计")
            continue
        rot = Rotation.from_quat(q[good])
        excursion = np.max(np.linalg.norm(xyz[good]-xyz[good[0]],axis=1))
        swing = np.degrees((rot*rot[0].inv()).magnitude()).max()
        if excursion>1 or swing>5:
            print(f"  仍有明显运动，距起点最多 {excursion:.2f} mm / {swing:.2f}°，跳过静止统计")
            continue
        report_interval(t[good],xyz[good],q[good])
        if comparing:
            before = step_rms(t[good],xyz[good],q[good])
            after = step_rms(t[good],filtered[good],fq[good])
            print(f"  8 ms 步间变化 RMS，位置 {before[0]:.5f} → {after[0]:.5f} mm，"
                  f"姿态 {before[1]:.5f} → {after[1]:.5f}°")


if __name__ == "__main__":
    paths = list(map(Path,sys.argv[1:]))
    if not paths:
        candidates = [p for pattern in ("Guide_*.csv","Still_*.csv") for p in ROOT.glob(pattern)]
        if not candidates:
            raise SystemExit("没有 TouchMeasurements 记录")
        paths = [max(candidates, key=lambda p:p.stat().st_mtime_ns)]
    for path in paths:
        analyze(path)
