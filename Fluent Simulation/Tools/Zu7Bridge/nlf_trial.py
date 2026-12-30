"""Shared A/B inputs. No SDK or control calls. Time is an integer EDG tick, never wall time."""
import csv
import hashlib
import io
import math
from pathlib import Path

HZ = 125
BASELINE = 2 * HZ
PERIOD = 1 / HZ
HOLD = 3 * HZ
# Base Z, base Y, ZYX pitch (degrees). Change just one component at a time.
STOPS = (
    ("Z+", (15.,0.,0.)), ("Z-", (-15.,0.,0.)), ("Z0", (0.,0.,0.)),
    ("Y+", (0.,15.,0.)), ("Y-", (0.,-15.,0.)), ("Y0", (0.,0.,0.)),
    ("P+", (0.,0.,30.)), ("P-", (0.,0.,-30.)), ("P0", (0.,0.,0.)),
)
# 15:27 log, 96 ms windows: XYZ P95 81.06 mm/s, attitude P95 29.94 deg/s.
LINEAR_RATE = 81.0
PITCH_RATE = 30.0
JOINT_RATE = 120.0  # per joint, independent of Cartesian planning
LINEAR_LIMITS = (LINEAR_RATE,600.,3600.)
ANGULAR_LIMITS = (PITCH_RATE,150.,1500.)


def ramp(distance,limits):
    """Integer-period jerk ramps, symmetric braking and an optional cruise."""
    v,a,j=limits
    # For a short leg, two triangles of acceleration (no cruise) suffice.
    to_speed=max(v/a,math.sqrt(v/j))
    to_distance=max(math.sqrt(distance/(2*a)),(distance/(2*j))**(1/3))
    n=max(1,math.ceil(min(to_speed,to_distance)*HZ))
    dt=n/HZ
    rate=min(v,a*dt,j*dt*dt)
    travel=max(2*n,math.ceil(distance*HZ/rate))
    return 2*n+travel,n


def fraction(k,total,n):
    """Integral of a bounded piecewise-constant jerk. Endpoints have zero v and a."""
    if 2*k>total:
        return 1.-fraction(total-k,total,n)
    if k>=2*n:
        return (k-n)/(total-2*n)
    return (k**3-2*max(0,k-n)**3)/(6*n*n*(total-2*n))


def timing():
    cursor=BASELINE
    before=(0.,0.,0.)
    for label, target in STOPS:
        dz,dy,dp=(b-a for a,b in zip(before,target,strict=True))
        if not all(map(math.isfinite,target)) or sum(v!=0 for v in (dz,dy,dp))!=1:
            raise ValueError("实验每段只能改变一个分量")
        duration,n=ramp(abs(dp) if dp else math.hypot(dz,dy),ANGULAR_LIMITS if dp else LINEAR_LIMITS)
        yield label,cursor,cursor+duration,cursor+duration+HOLD,n
        cursor+=duration+HOLD
        before=target
    if before!=(0.,0.,0.):
        raise ValueError("末段必须回到起点")


LEGS=tuple(timing())
N=LEGS[-1][3]
EXTENTS=tuple(max(abs(p[k]) for _,p in STOPS) for k in range(3))
DESCRIPTION=(f"基座 Z ±{EXTENTS[0]:g} mm / Y ±{EXTENTS[1]:g} mm · 俯仰 ±{EXTENTS[2]:g}°"
             f" · 每组约 {N/HZ:g} 秒")


def profile():
    # Every stop is exactly constant through the complete observation window.
    zero = (0.,0.,0.)
    before = zero
    for _ in range(BASELINE):
        yield ("baseline", *zero)
    for (label, target),(_,start,stop,_,n) in zip(STOPS,LEGS,strict=True):
        duration=stop-start
        for k in range(duration):
            f = fraction(k,duration,n)
            yield ("move_"+label, *(a + (b-a)*f for a,b in zip(before,target)))
        for _ in range(HOLD):
            yield ("hold_"+label, *target)
        before = target


POINTS = tuple(profile())


def encode():
    text = io.StringIO(newline="")
    dest = csv.writer(text,lineterminator="\n")
    dest.writerow(("index","elapsed_ms","phase","base_dz_mm","base_dy_mm","pitch_delta_deg"))
    for i, row in enumerate(POINTS):
        dest.writerow((i,8*i,*row))
    return text.getvalue().encode("ascii")


DIGEST = hashlib.sha256(encode()).hexdigest()


def targets(anchor):
    """Offset only the selected component. Never integrate feedback into a new target."""
    if len(anchor)!=6 or not all(map(math.isfinite,anchor)):
        raise ValueError("无效实验起点")
    x,y,z,rx,ry,rz = anchor
    if max(abs(ry+math.radians(p[2])) for _,p in STOPS) >= math.radians(85):
        raise ValueError("实验起点接近欧拉角奇异位置")
    return tuple((x,y+dy,z+dz,rx,ry+math.radians(pitch),rz)
                 for _,dz,dy,pitch in POINTS)


if __name__ == "__main__":
    print("仅导出 A/B 共用相对轨迹，不连接控制器")
    path=Path(__file__).resolve().parents[2]/"output"/"Zu7Tool"/"NLF-AB"/f"NLF-AB-ZYP-{DIGEST[:10]}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        if path.read_bytes()!=encode():
            raise SystemExit("已有不同轨迹，保留原文件")
    else:
        with path.open("xb") as out:
            out.write(encode())
    print(path,len(POINTS),DIGEST)
