"""Zu7 单次对齐及 Unity 笛卡尔跟随。无参数只运行内存模拟。"""
import argparse
from collections import deque
import csv
import math
import json
import os
from pathlib import Path
from queue import SimpleQueue
import socket
import select
import struct
import sys
import threading
import time

from scipy.spatial.transform import Rotation
import nlf_trial

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "jakapak"))
from jakapak import JakaArm

SDK = Path("E:/Zzz/JAKA/SDK V2.3.4/Windows/WINDOWS_MSVC_V142_x64/Windows/python3/x64")
IP = "192.168.10.63"
LIMITS = [(-360,360), (-85,265), (-175,175), (-85,265), (-360,360), (-360,360)]
HEADER = struct.Struct("<IqBq")
POINT = struct.Struct("<6f")
MAGIC = 0x5A55374A
LOOPBACK = "127.0.0.1"
# Shared by Unity heartbeats, F4 frames and EDG feedback. Seconds.
LEASE = 1.0
FEEDBACK_LEASE = LEASE
EDG_PORT = 10020
EDG_CONTROL = 0
SERVO_STEPS = 1
SERVO_PERIOD = .008 * SERVO_STEPS
# Cartesian NLF: translation in mm, rotation in degrees.
SERVO_MAX_SPEED = 150.0
SERVO_ACCEL = 600.0
# JAKA's NLF_CART tuning guide warns of oscillation near a fixed target.
# Keep translational jerk independent of the Bridge acceleration limit.
# https://www.jaka.com/docs/documents/SDK/filter_setting.html
SERVO_JERK = 3600.0     # mm/s³, down 10% from the 21:45 run (4000)
XYZ_ENTRY = 1.0  # mm
XYZ_NOISE = .1
XYZ_STILL = .3
XYZ_SETTLE = .4  # seconds
TURN_SPEED = 30.0       # deg/s
TURN_ACCEL = 150.0      # deg/s²
TURN_NOISE = math.radians(.12)
TURN_ENTRY = math.radians(5.0)
TURN_STILL = math.radians(.5)
TURN_SETTLE = .4  # seconds inside the stationary band before re-arming
TURN_STEP = math.radians(TURN_SPEED)*SERVO_PERIOD
# Combined angle still to send, including the three-sample smoothing window.
TURN_PENDING = 2*TURN_STEP
# Recover the reference lost to the entry deadband and previous strokes
# only out of spare travel during new pen motion.
TURN_RECOVERY = .25
SERVO_NLF = (SERVO_MAX_SPEED, SERVO_ACCEL, SERVO_JERK,
             TURN_SPEED, TURN_ACCEL, TURN_ACCEL/.100)
# F5 waits for feedback from a single non-blocking MoveJ. This is not a
# motion duration, a heartbeat lease or the F4 streaming deadline.
F5_WAIT = 5.0
# Local A/B stream limits. Only the diagnostic path uses these three
# checks. F5 acquisition, controller network handling and F4 are distinct.
AB_CYCLE_MS = 80.0
AB_HISTORY = .240
AB_SLOW_MS = 16.0  # trace only
NETWORK_STOP_MS = 500
clock = time.monotonic


def local_ip(target=IP):
    """Local NIC address used to reach the controller (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((target, 10000))
        ip = s.getsockname()[0]
    finally:
        s.close()
    require(ip and not ip.startswith("127."), f"无法确定机器人网卡 IP: {ip}")
    return ip


def numbers(value):
    """Flatten pybind11 structs/lists into ordered floats."""
    if isinstance(value, bool):
        return []
    if isinstance(value, (int, float)):
        return [float(value)]
    if isinstance(value, dict):
        out = []
        for item in value.values():
            out.extend(numbers(item))
        return out
    if isinstance(value, (list, tuple)):
        out = []
        for item in value:
            out.extend(numbers(item))
        return out
    return []


def pose_from_lists(tcp, qrad):
    tcp = list(map(float, tcp))
    qrad = list(map(float, qrad))
    require(len(tcp) == 6 and all(math.isfinite(v) for v in tcp), "invalid TCP feedback")
    require(len(qrad) == 6 and all(math.isfinite(v) for v in qrad), "invalid joint feedback")
    q = list(map(math.degrees, qrad))
    check_point(q)
    require(any(q), "已上电但六轴全零，请核对示教器实际关节角")
    return q, tcp


def parse_edg_status_full(ret):
    code = ret[0] if isinstance(ret, (tuple, list)) and ret else "?"
    require(isinstance(ret, (tuple, list)) and len(ret) >= 2 and ret[0] == 0,
            f"edg_get_stat rc={code}")
    data = ret[1]
    if isinstance(data, dict):
        data = list(data.values())
    require(isinstance(data, (list, tuple)) and len(data) >= 4,
            "unexpected EDGState layout: " + (f"type={type(data).__name__} len={len(data) if isinstance(data,(list,tuple)) else '-'} sample={repr(data)[:160]}"))
    joints = numbers(data[0])
    # EDGState: joint positions, joint velocities (rad/s), joint torques, Cartesian pose, ...
    jvel = numbers(data[1]) if len(data) > 1 else []
    cart = numbers(data[3])
    require(len(joints) >= 6 and len(cart) >= 6,
            "unexpected EDGState pose: " + (f"joints={repr(data[0])[:80]} cart={repr(data[3])[:80]}"))
    q, tcp = pose_from_lists(cart[:6], joints[:6])
    vel = jvel[:6] if len(jvel) >= 6 and all(math.isfinite(v) for v in jvel[:6]) else None
    return q, tcp, vel


def simple_state(data):
    require(isinstance(data, (list, tuple)) and len(data) >= 4,
            "unexpected RobotStatus_simple layout")
    try:
        errcode = int(data[0])
        powered = int(data[2])
        enabled = int(data[3])
    except (TypeError, ValueError):
        raise RuntimeError("invalid RobotStatus_simple values")
    require(powered in (0, 1) and enabled in (0, 1), "invalid RobotStatus_simple flags")
    require(not enabled or powered, "上电与使能状态不一致")
    return (0 if errcode == 0 else 1, powered, enabled), errcode, str(data[1])


def ticks():
    return 621355968000000000 + time.time_ns() // 100


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def frame_pose(result, requested):
    """The local jkrc frame getters return (rc, id, [x, y, z, rx, ry, rz])."""
    require(isinstance(result, (tuple, list)) and len(result) == 3 and
            result[0] == 0 and result[1] == requested, f"坐标系返回编号不符 {result!r}")
    pose = result[2]
    require(isinstance(pose, (tuple, list)) and len(pose) == 6 and
            all(type(v) in (int, float) and math.isfinite(v) for v in pose),
            f"坐标系参数无效 {pose!r}")
    return tuple(pose)


def difference(a, b):
    return max(abs(x-y) for x,y in zip(a,b,strict=True))


def check_point(q):
    require(len(q) == 6, "expected six joints")
    for i, (value, (lo, hi)) in enumerate(zip(q, LIMITS)):
        require(lo <= value <= hi, f"J{i+1} limit")


def validate(data):
    require(len(data) >= 25, "short packet")
    n, = struct.unpack_from("<i", data, HEADER.size)
    require(n == 2 and len(data) == 25 + 2*POINT.size, "expected start and one MoveJ goal")
    path = list(POINT.iter_unpack(data[25:]))
    for point in path:
        check_point(point)
    require(difference(*path) <= 180.001, "joint detour")
    return path


class Mock:
    """Offline only. This object does not load jkrc or connect to a robot."""
    def __init__(self):
        self.q = [100.93,32.43,-63.48,143.13,-288.76,132.79]
        self.target = self.q.copy()
        self.moves = self.aborts = self.disables = 0

    def get_robot_status(self):
        data = [0]*24
        data[19] = self.get_joint_position()[1]
        data[18] = self.get_tcp_position()[1]
        data[1] = self.is_in_pos()[1]
        data[2:4] = self.get_robot_state()[1][1:]
        data[22] = 1
        return 0, data

    def get_robot_state(self):
        return 0, (0,1,int(self.disables==0))

    def disable_robot(self):
        self.disables+=1
        return (0,)

    def get_joint_position(self):
        self.q = [a+max(-.1,min(.1,b-a)) for a,b in zip(self.q,self.target)]
        return 0, list(map(math.radians,self.q))

    def get_tcp_position(self):
        return 0, [-213,679,105,3.1,.5,-2.2]

    def is_in_pos(self):
        return 0, difference(self.q,self.target)<.0001

    def joint_move_extend(self, q, mode, block, speed, acc, tol):
        require(mode == 0 and not block and 0<speed<=math.radians(5) and
                0<acc<=math.radians(10) and tol==0, "command parameters")
        self.target = list(map(math.degrees,q))
        self.moves += 1
        return (0,)

    def motion_abort(self):
        self.target = self.q.copy()
        self.aborts += 1
        return (0,)


def report(*args, **kwargs):
    # Unity can dispose its redirected streams before shutdown completes.
    try:
        print(*args, **kwargs)
    except (OSError, ValueError):
        pass


class SessionTrace:
    """Use a single ordered CSV writer. Only A/B sessions opt into background IO."""
    def __init__(self,writer):
        self.writer=writer
        self.rows=SimpleQueue()
        self.worker=None
        self.error=None

    def background(self):
        if self.worker is None:
            worker=threading.Thread(target=self._write,name="Zu7 CSV")
            worker.start()
            self.worker=worker

    def _write(self):
        try:
            while (row:=self.rows.get()) is not None:
                self.writer.writerow(row)
        except Exception as exc:
            self.error=exc

    def writerow(self,row):
        if self.worker is None:
            self.writer.writerow(row)
        elif self.error is None:
            # A/B rows are freshly built. The writer never touches the SDK.
            self.rows.put(row)

    def check(self):
        if self.error is not None:
            raise RuntimeError(f"实验 CSV 写入失败 · {self.error}") from self.error

    def __enter__(self):
        return self

    def __exit__(self,exc_type,exc,tb):
        # Never join during abort, servo exit, filter restoration or disable.
        if self.worker is not None:
            self.rows.put(None)
            self.worker.join()
            if exc_type is None:
                self.check()
            elif self.error is not None:
                report(f"实验 CSV 写入失败 · {self.error}",flush=True)


class Arm(JakaArm):
    """Use jakapak readers, with explicit login/logout and checked nonblocking moves."""
    def __init__(self, rc, trace):
        super().__init__(ip=IP, dry_run=isinstance(rc,Mock))
        self.rc = rc
        self.trace = trace
        self.frame_ids = None
        self.disabled_verified = False
        self.pending = False
        # Exercise the same jakapak readers for physical and injected mock RCs.
        self.reader = JakaArm(ip=IP)
        self.reader.rc = self

    def get_joint_position(self):
        return 0, self.call("get_joint_position")

    def get_tcp_position(self):
        return 0, self.call("get_tcp_position")

    def call(self, name, *args, full_result=False):
        start = clock()
        result = "exception"
        try:
            ret = getattr(self.rc,name)(*args)
            require(isinstance(ret,(tuple,list)) and len(ret)>0, name+" invalid response")
            result = ret[0]
            self._chk(ret,name)
            if full_result:
                return ret
            return ret[1] if len(ret)==2 else None
        finally:
            elapsed = (clock()-start)*1000
            self.trace.writerow([ticks(),name,round(elapsed,3),result,*args])
            if name in ("login","enable_robot","joint_move_extend","motion_abort","disable_robot","logout") or result != 0:
                report(f"SDK {name} rc={result} {elapsed:.1f} ms",flush=True)
            elif elapsed >= 100 and name != "get_robot_status":
                report(f"慢调用 {name} {elapsed:.1f} ms",flush=True)

    def connect(self):
        if not self.dry_run:
            self.call("login", 0)  # Explicit TCP for this controller.

    def disconnect(self):
        if not self.dry_run:
            self.call("logout")

    def read_coordinates(self):
        # Menu 1 only. Never add these blocking calls to an EDG session.
        for kind, label, zero in (("tool", "工具", "法兰"), ("user_frame", "用户坐标系", "基座")):
            index = self.call(f"get_{kind}_id")
            require(type(index) is int and 0 <= index <= 15, f"{label}编号无效 {index!r}")
            result = self.call(f"get_{kind}_data", index, full_result=True)
            pose = frame_pose(result, index)
            self.trace.writerow([ticks(), "frame_pose", 0, kind, index, *pose])
            suffix = f"（{zero}）" if index == 0 else ""
            report(f"{label} {index}{suffix} · XYZ mm {pose[:3]} · RPY rad {pose[3:]}", flush=True)

    def disable_and_verify(self):
        try:
            enabled = self.state()[2]
        except Exception:
            enabled = True  # An unreadable status must not skip the disable request.
        if enabled:
            report("正在关闭伺服使能…", flush=True)
            self.call("disable_robot")
        deadline = clock() + 15
        while True:
            state = self.state()
            if state[2] == 0:
                self.disabled_verified = True
                self.trace.writerow([ticks(),"disabled_verified",0,state])
                action = "已请求并确认下使能" if enabled else "退出检查时已未使能，未调用 disable_robot"
                report(f"{action} · 本体上电状态 {state[1]}", flush=True)
                return
            require(clock() < deadline, "关闭使能反馈超时")
            time.sleep(.2)

    def finish(self, mode):
        try:
            if mode in ("startup", "demo", "align", "follow"):
                try:
                    self.stop()
                finally:
                    try:
                        self.disable_and_verify()
                    except BaseException:
                        report("未确认关闭使能，请立即核对示教器状态", file=sys.stderr, flush=True)
                        raise
        finally:
            self.disconnect()

    def prepare(self):
        if not self.dry_run:
            self.call("set_network_exception_handle",NETWORK_STOP_MS,2)

    def state(self):
        state = tuple(self.call("get_robot_state"))
        require(len(state) == 3 and all(v in (0, 1) for v in state), "控制柜状态异常")
        require(not state[2] or state[1], "上电与使能状态不一致")
        return state

    def wait_state(self, index, name):
        deadline = clock() + 20
        while clock() < deadline:
            state = self.state()
            require(not state[0], "急停已触发")
            if state[index]:
                return state
            time.sleep(.2)
        raise RuntimeError(name + "反馈超时，请核对示教器状态")

    def startup(self, alignment=False, alive=lambda:True):
        state = self.state()
        require(not state[0], "急停已触发")
        if not state[1]:
            require(alive(),"Unity disconnected")
            print("请求本体上电")
            self.call("power_on")
            state = self.wait_state(1, "上电")
        if not state[2]:
            require(alive(),"Unity disconnected")
            print("本体已上电，正在使能")
            self.call("enable_robot")
            self.wait_state(2, "使能")
        tcp = self.reader.get_tcp()
        require(len(tcp) == 6 and all(math.isfinite(v) for v in tcp), "TCP 反馈无效")
        print("已上电、已使能" if alignment else "已上电、已使能，读取完成后自动关闭使能")
        print("TCP (mm)  X %.3f  Y %.3f  Z %.3f" % tuple(tcp[:3]))
        print("RPY (rad) RX %.5f  RY %.5f  RZ %.5f" % tuple(tcp[3:]))

    def read(self):
        begin = clock()
        cycle_stamp = ticks()
        state = self.state()
        require(state[1], "本体未上电 · 菜单 4 为现场上电与使能")
        pos = self.call("is_in_pos")
        require(pos in (0,1), "invalid in-position flag")
        # Only q and TCP go on the wire. Date both from the first pose request.
        # Keep begin for full-cycle deadlines, including state and idle reads.
        stamp = ticks()
        q = list(map(math.degrees,self.reader.get_joints()))
        tcp = self.reader.get_tcp()
        check_point(q)
        require(len(tcp)==6 and all(math.isfinite(x) for x in tcp), "invalid TCP")
        require(any(q), "已上电但六轴全零，请核对示教器实际关节角")
        self.trace.writerow([cycle_stamp,"sample",round((clock()-begin)*1000,3),state,*q,*tcp,pos,stamp])
        return Sample(begin,stamp,q,tcp,state,bool(pos))

    def snapshot(self):
        # JAKA Python RobotStatus. No parallel access to the RC handle.
        begin,stamp = clock(),ticks()
        data = self.call("get_robot_status")
        require(isinstance(data,(list,tuple)) and len(data) in (24,25),
                "unexpected RobotStatus layout: "+str(len(data) if isinstance(data,(list,tuple)) else type(data)))
        require(data[0]==0 and data[22]==1 and not any(data[5:8]),
                f"RobotStatus error={data[0]} flags={data[5:8]} connected={data[22]}")
        state = (data[23],data[2],data[3])
        require(all(v in (0,1) for v in (*state,data[1])), "invalid RobotStatus flags")
        q = list(map(math.degrees,data[19]))
        tcp = list(map(float,data[18]))
        check_point(q)
        require(any(q) and len(tcp)==6 and all(map(math.isfinite,tcp)), "invalid RobotStatus pose")
        # Python RobotStatus slots 8/9 are user/tool. Keep the old sample columns intact.
        ids = (data[9], data[8])
        if ids != self.frame_ids:
            self.frame_ids = ids
            self.trace.writerow([stamp, "frame_ids", 0, "RobotStatus", *ids])
            note = "（法兰，刀尖偏移未生效）" if ids[0] == 0 else ""
            report(f"[坐标] 工具 {ids[0]}{note} · 用户坐标系 {ids[1]}", flush=True)
        self.trace.writerow([stamp,"sample",round((clock()-begin)*1000,3),state,*q,*tcp,data[1],stamp])
        return Sample(begin,stamp,q,tcp,state,bool(data[1]))

    def verify_snapshot(self,alive=lambda: True,timeout=LEASE):
        # No target has been accepted. Retry only slow reads, never errors or motions.
        for attempt in range(4):
            require(alive(),"Unity disconnected")
            reference = self.read()
            require(reference.state==(0,1,1), "controller not ready")
            if clock()-reference.start < timeout:
                current = self.snapshot()
                require(current.state==(0,1,1), "controller not ready")
                if clock()-current.start < timeout:
                    break
            report(f"等待首帧 · 慢采样 {attempt+1}/4",flush=True)
        else:
            raise RuntimeError("startup feedback timeout")
        require(reference.state==current.state and reference.idle==current.idle and
                difference(reference.q,current.q)<=.05 and
                difference(reference.tcp[:3],current.tcp[:3])<=1 and
                difference(reference.tcp[3:],current.tcp[3:])<=.01,
                "RobotStatus differs from separate SDK reads")
        report("RobotStatus 已与独立读取核对",flush=True)

    def pose_packet(self, session, seq):
        # Fresh telemetry only. Never used to authorize a move or report completion.
        stamp = ticks()
        q = list(map(math.degrees,self.reader.get_joints()))
        tcp = self.reader.get_tcp()
        check_point(q)
        require(any(q) and len(tcp)==6 and all(map(math.isfinite,tcp)), "invalid post-command pose")
        self.trace.writerow([stamp,"post_move_pose",round((ticks()-stamp)/10000,3),"pose",*q,*tcp])
        return pose_bytes(session,seq,stamp,q,tcp)

    def issue(self, target, speed, timeout=LEASE):
        check_point(target)
        report("TX MoveJ deg "+" ".join(f"{a:.3f}" for a in target),flush=True)
        self.pending = True
        started=clock()
        self.call("joint_move_extend",list(map(math.radians,target)),0,False,
                  math.radians(speed),math.radians(10),0.0)
        require(clock()-started < timeout, f"joint_move_extend timeout · {timeout:g} s")

    def stop(self):
        if self.pending:
            self.pending = False
            self.call("motion_abort")


class Sample:
    def __init__(self, start, stamp, q, tcp, state, idle, dq_deg_s=None):
        self.start,self.stamp,self.q,self.tcp = start,stamp,q,tcp
        self.state,self.idle = state,idle
        self.dq_deg_s = dq_deg_s

    def check(self, phase="", timeout=LEASE):
        age = clock()-self.start
        if not age < timeout:
            raise RuntimeError(f"{phase}反馈过期 {age*1000:.1f} ms，时限 {timeout*1000:.0f} ms · stale measurement")
        self.verify_state()

    def verify_state(self):
        require(len(self.state)==3,"invalid state")
        require(self.state[0]==0,"ESTOP_ACTIVE")
        require(self.state[1]==1,"POWER_OFF")
        require(self.state[2]==1,"SERVO_DISABLED")

    def packet(self, session, seq):
        return pose_bytes(session,seq,self.stamp,self.q,self.tcp)


def pose_bytes(session,seq,stamp,q,tcp):
    return ",".join(map(str,["ZU7v1","LIVE",session,seq,stamp,*q,*tcp])).encode()


class Motion:
    def __init__(self,path,speed,timeout=LEASE):
        self.path,self.speed = path,speed
        self.timeout = timeout
        self.index = 0
        self.begin = None
        self.stable = None

    def advance(self, arm, sample, permit):
        sample.check(timeout=self.timeout)
        permit()
        goal = self.path[self.index]
        error = difference(sample.q,goal)
        if self.index==0:
            require(sample.idle and error<=.05,"start changed or busy")
            if len(self.path)==1:
                require(error<=.08,"single point mismatch")
        else:
            previous = self.path[self.index-1]
            for x, a, b in zip(sample.q, previous, goal):
                require(min(a,b)-.15 <= x <= max(a,b)+.15, "joint tracking deviation")
            at_goal = sample.idle and error <= .08
            # The travel deadline applies until arrival. The required dwell
            # verifies a stationary endpoint and is not additional travel.
            if self.stable is None or not at_goal:
                require(clock()-self.begin < 5 + 2*difference(previous,goal)/self.speed, "MoveJ timeout")
            if not at_goal:
                self.stable=None
                return False
            if self.stable is None:
                self.stable=sample.start
            # Require fresh feedback following submission, including a final dwell.
            dwell=.5 if self.index==len(self.path)-1 else .04
            if sample.start-self.stable<dwell:
                return False
            arm.pending=False
        if self.index==len(self.path)-1 or (self.index==0 and difference(sample.q,self.path[-1])<=.02):
            return True
        permit()
        # Reacquire the start before issuing a new command. A slow read must
        # never authorize movement or advance the index without a submission.
        if clock()-sample.start >= LEASE:
            return False
        self.index+=1
        self.stable=None
        arm.issue(self.path[self.index],self.speed,self.timeout)
        self.begin=clock()
        return False


def demo(arm, delta):
    require(.2<=abs(delta)<=.5, "J6 delta must be ±0.2 to ±0.5 degrees")
    start = arm.read()
    start.check()
    require(start.idle,"robot busy")
    target = start.q.copy()
    target[5]+=delta
    check_point(target)
    print("J6 起点 %.4f° 目标 %.4f°" % (start.q[5],target[5]))
    if not arm.dry_run:
        require(input("单次 J6 动作，设置断网停止 500 ms。现场确认后键入 MOVE，其他输入取消 > ")=="MOVE","cancelled")
    arm.prepare()
    move=Motion([start.q,target],1)
    last=None
    while True:
        s=arm.read()
        require(last is None or s.start-last<LEASE,"feedback gap")
        last=s.start
        if move.advance(arm,s,lambda: None):
            print("到位 J6 %.4f° 最大关节误差 %.4f°" % (s.q[5],difference(s.q,target)))
            return
        time.sleep(.02)

def matching_start(reference,s,frame_ids):
    """A saved run is evidence only. No pose from it is a control target."""
    if reference is None or frame_ids!=(0,0) or not s.idle or difference(reference.q,s.q)>5:
        return False
    angle=(Rotation.from_euler("xyz",reference.tcp[3:])*Rotation.from_euler("xyz",s.tcp[3:]).inv()).magnitude()
    return math.dist(reference.tcp[:3],s.tcp[:3])<=.3 and angle<=math.radians(.1)


class Bridge:
    """UDP owns a separate thread. Only the sampling loop calls the SDK."""
    def __init__(self, sock, session):
        self.sock,self.session = sock,session
        self.client = None
        self.path = None
        self.sent = self.last = 0
        self.probe = None
        self.failure = None
        self.status = "ACCEPTED"
        self.follow = None
        self.trial = None
        self.configuring_trial = False
        self.trial_anchor = None
        self.trial_ready_at = None
        self.reference = None
        self.reference_offered = False
        self.reuse_a = False
        self.quit = threading.Event()
        self.lock = threading.Lock()
        self.worker=threading.Thread(target=self.listen,daemon=True)

    def permit(self):
        with self.lock:
            require(not self.failure,self.failure)
            # An SDK call can stall the Python listener. Consume already queued
            # datagrams before selecting the next target, even on the SDK thread.
            if self.follow is not None or self.trial or (self.client and clock()-self.last >= LEASE):
                self.drain_locked()
            require(not self.failure,self.failure)
            age = clock()-self.last
            require(age<LEASE,f"heartbeat timeout · {self.status} 上次目标年龄 {age*1000:.1f} ms")

    def receive(self,data,addr):
        if len(data)<HEADER.size:
            return
        magic,session,kind,stamp=HEADER.unpack_from(data)
        if magic!=MAGIC or session!=self.session or addr[0]!=LOOPBACK:
            return
        age=(ticks()-stamp)/1e7
        if kind==2 and addr==self.client:
            self.failure="cancelled"
            return
        # The SDK can hold the interpreter across preparation and teardown.
        # Only outside streaming, check queued heartbeats by original send time.
        # No queued start edge or stale heartbeat can authorize a move.
        if kind==8 and self.configuring_trial and self.trial and addr==self.client:
            require(not self.failure and self.follow is None and
                    data[HEADER.size:]==b"ZYP3"+self.trial.encode("ascii"),"实验心跳组别不符")
            require(0<=age<F5_WAIT and 0<(stamp-self.sent)/1e7<LEASE,"实验心跳中断")
            self.sent=stamp
            if age<LEASE:
                self.last=clock()-age
                return self.status
            return
        if (kind==1 and addr==self.client and self.follow is None and self.trial is None and
                len(data)==HEADER.size and stamp>self.sent and LEASE<=age<F5_WAIT):
            # A blocking SDK call may leave a queue of heartbeats. Account for
            # their original send intervals only. Never refresh self.last or
            # acknowledge a stale packet: permit() still needs a live heartbeat.
            if (stamp-self.sent)/1e7>=LEASE:
                self.failure="heartbeat gap"
            self.sent=stamp
            return
        if not 0<=age<LEASE:
            if kind in (4,5,6,8,9) and addr==self.client:
                self.failure=f"Unity UDP 目标过期 {age*1000:.1f} ms"
            return
        if kind==3 and len(data)==HEADER.size:
            if self.client:
                return "USED"
            self.probe=(addr,clock())
            return "READY"
        if kind==0 and self.client is None:
            if not self.probe or self.probe[0]!=addr or clock()-self.probe[1]>=LEASE:
                return "FAULT stale handshake"
            self.path=validate(data)
            self.client=addr
            self.sent,self.last=stamp,clock()-age
            return "ACCEPTED"
        if addr!=self.client:
            return
        if kind==7 and self.status=="HOLD":
            request=data[HEADER.size:]
            require(request in (b"ZYP3",b"ZYP3R"),"实验版本不匹配，请更新 Unity 和 Bridge")
            if self.trial_ready_at is None:
                self.trial_ready_at=ticks()
            if request==b"ZYP3R" and self.reference is not None:
                self.reference_offered=True
                return f"AB_PROFILE4 {nlf_trial.DIGEST} {self.reference.sha} {self.reference.name[:15]} {nlf_trial.DESCRIPTION}"
            return "AB_PROFILE3 "+nlf_trial.DIGEST+" "+nlf_trial.DESCRIPTION
        # 9 is a NEW B from point zero, bound to an explicitly offered A file.
        # Ordinary B (6) remains restricted to the current session's WAIT_B.
        # A heartbeat cannot start, resume or advance a test, even after packet loss.
        if kind in (5,6,8,9):
            payload=data[HEADER.size:]
            if kind==8:
                require(payload in (b"ZYP3A",b"ZYP3B"),"实验心跳格式错误")
                group=chr(payload[-1])
                if group=="A" and self.status=="AB WAIT_B":
                    require(0<(stamp-self.sent)/1e7<LEASE,"等待 B 时实验心跳中断")
                    self.sent,self.last=stamp,clock()-age
                    return self.status  # lost completion notice, no new motion
                require(self.trial==group,"实验尚未启动或组别不符")
            else:
                group="A" if kind==5 else "B"
                expected=b"ZYP3"+nlf_trial.DIGEST.encode("ascii")
                if kind==9:
                    require(self.reference_offered and self.reference is not None,"尚未核验历史 A")
                    expected+=self.reference.sha.encode("ascii")
                require(payload==expected,"实验轨迹版本或 A 记录不符")
                require(self.trial is None and self.trial_ready_at is not None and
                        stamp>self.trial_ready_at and self.status==("AB WAIT_B" if kind==6 else "HOLD"),
                        "实验仅接受就绪后新发出的本组启动请求")
            require(not self.failure and self.follow is None and clock()-self.last<LEASE and
                    0<(stamp-self.sent)/1e7<LEASE,"实验心跳中断")
            if kind!=8:
                self.trial_ready_at=None
                self.reuse_a=kind==9
                if self.reuse_a:
                    self.trial_anchor=self.reference.tcp
                self.reference_offered=False
                self.trial=group
                self.configuring_trial=True
                self.status="AB "+group+" PREP"
            self.sent,self.last=stamp,clock()-age
            return self.status
        if self.trial is not None:
            return
        if kind==4 and self.status in ("HOLD","FOLLOW"):
            require(self.trial_ready_at is None,"实验会话不能切换到 F4")
            require(not self.failure and clock()-self.last<LEASE,"F5/F4 心跳中断")
            frame=json.loads(data[HEADER.size:])
            require(frame[1]==stamp,"跟随时间戳不匹配")
            if self.follow is None:
                self.follow=FollowInput(session)
                self.follow.permit=self.permit
            self.follow.accept(frame)
            self.sent,self.last=stamp,clock()-age
            self.status="FOLLOW"
            return
        if kind==1 and len(data)==HEADER.size and stamp>self.sent:
            if (stamp-self.sent)/1e7>=LEASE:
                self.failure="heartbeat gap"
            self.sent,self.last=stamp,clock()-age
            return "FAULT "+self.failure if self.failure else self.status

    def drain_locked(self):
        # Both consumers take the same lock BEFORE recv, preserving wire order.
        # Validate every frame (including clutch transitions), retain only latest.
        for _ in range(256):
            try:
                data,addr=self.sock.recvfrom(65535)
            except BlockingIOError:
                return
            response=self.receive(data,addr)
            if response:
                self.sock.sendto(response.encode(),addr)
            if self.failure:
                return
        raise RuntimeError("UDP 连续积压 256 帧，停止跟随")

    def listen(self):
        self.sock.setblocking(False)
        while not self.quit.is_set():
            try:
                if select.select([self.sock],[],[],.04)[0]:
                    with self.lock:
                        self.drain_locked()
                        if self.failure:
                            return
            except Exception as exc:
                with self.lock:
                    self.failure=str(exc)
                return

    def set_status(self,message):
        with self.lock:
            self.status=message
            self.sock.sendto(message.encode(),self.client)

    def wait_for_b(self,alive):
        # Exit/teardown can block. Account for cancellation and expired
        # watchdog packets before advertising a separate run.
        with self.lock:
            self.drain_locked()
            require(not self.failure,self.failure)
            require(alive(),"Unity disconnected")
            require(self.trial=="A" and clock()-self.last<LEASE,"A 结束时实验心跳中断")
            self.trial=None
            self.configuring_trial=False
            self.trial_ready_at=ticks()
            self.status="AB WAIT_B"
            self.sock.sendto(self.status.encode(),self.client)

    def run(self,arm,publish,alive=lambda: True,reference=None):
        self.worker.start()
        move=None
        last=None
        count=0
        done=False
        waiting_since=clock()
        next_report=waiting_since
        try:
            while True:
                require(alive(), "Unity disconnected")
                require(self.client or clock()-waiting_since < 60, "F5 wait timeout")
                s=arm.snapshot()
                phase = "F5 保持" if done else ("F5 对齐" if move and move.index else "F5 起点")
                s.check(phase,F5_WAIT)
                now=clock()
                require(alive(),"Unity disconnected")
                gap=0 if last is None else (s.start-last)*1000
                if last is not None and s.start-last >= F5_WAIT:
                    raise RuntimeError(f"{phase}采样间隔 {gap:.1f} ms，时限 {F5_WAIT:g} s · feedback gap")
                # A delayed in-flight reading still checks state and joint
                # travel. For the start, arrival or handoff, wait for a fresh
                # snapshot within the F5 window, without publishing an old pose.
                if now-s.start >= LEASE and (not move or not move.index or s.idle or done):
                    if self.path:
                        self.permit()
                    if move:
                        move.stable=None
                    since = last if last is not None else waiting_since
                    require(now-since < F5_WAIT, f"{phase}等待新反馈超时 {F5_WAIT:g} s")
                    continue
                last=s.start
                if now>=next_report:
                    report(f"RX #{count+1} 状态 {(now-s.start)*1000:.1f} ms 间隔 {gap:.1f} ms 到位 {int(s.idle)} J6 {s.q[5]:.2f}°",flush=True)
                    next_report=now+.5
                count+=1
                publish(s.packet(self.session,count))
                with self.lock:
                    require(not self.failure,self.failure)
                    path=self.path
                    follow=self.follow
                    trial=self.trial
                if done:
                    self.permit()
                    if trial:
                        count=run_nlf_trial(self,arm,trial,publish,count,alive)
                        if trial=="B":
                            self.set_status("DISABLING")
                            arm.disable_and_verify()
                            self.set_status("DONE")
                            return
                        self.wait_for_b(alive)
                        last=clock()
                        continue
                    if follow is not None:
                        return follow_session(arm,self.session,follow,count,publish,alive)
                elif path:
                    self.permit()
                    if move is None:
                        move=Motion(path,5,F5_WAIT)
                        print(f"已收到 {len(path)-1} 段，起点 {path[0]}，终点 {path[-1]}",flush=True)
                        # Acquire a fresh, post-request sample before accepting the start.
                        continue
                    previous=move.index
                    done=move.advance(arm,s,self.permit)
                    if done:
                        if matching_start(reference,s,arm.frame_ids):
                            self.reference=reference
                        self.set_status("HOLD")
                        report("[F5] 对齐完成 · 保持上电和使能 · F4 跟随 · Esc 下使能",flush=True)
                    elif previous!=move.index:
                        self.set_status(f"RUN {move.index}/{len(path)-1}")
                        self.permit()
                        require(alive(),"Unity disconnected")
                        # The pre-command sample was checked before issue. Only
                        # the new pose may be used for post-command telemetry.
                        pose_start=clock()
                        frame=arm.pose_packet(self.session,count+1)
                        elapsed=clock()-s.start
                        require(elapsed<F5_WAIT,f"F5 提交及补读超时 ≥{F5_WAIT:g} s")
                        self.permit()
                        last=pose_start
                        report(f"[F5] 起点采样至补读完成 {elapsed*1000:.1f} ms / {F5_WAIT:g} s",flush=True)
                        count+=1
                        publish(frame)
                        self.set_status(f"POSE {count}")
                time.sleep(max(0,.04-(clock()-s.start)))
        except BaseException as exc:
            if done and str(exc) in ("cancelled","Unity disconnected"):
                report("[Zu7] 结束已对齐会话，正在下使能",flush=True)
                return
            try:
                arm.stop()
            finally:
                if self.client and not arm.disabled_verified:
                    self.set_status("FAULT "+(str(exc) or "interrupted"))
            raise
        finally:
            self.quit.set()
            self.worker.join(.5)


def live_rc():
    require((SDK/"jkrc.pyd").exists(),f"SDK missing {SDK}")
    sys.path.insert(0,str(SDK))
    with os.add_dll_directory(str(SDK)):
        import jkrc
        require(Path(jkrc.__file__).resolve()==(SDK/"jkrc.pyd").resolve(),"unexpected SDK")
        return jkrc.RC(IP)


class FollowInput:
    """Private Unity pipe. Never replay a backlog after a blocking SDK call."""
    def __init__(self, session):
        self.session = session
        self.lock = threading.Lock()
        self.frame = None
        self.last_release = None  # (clutch, sequence, Unity ticks), even after a rapid re-grip
        self.permit = None
        self.failure = None
        self.changed = threading.Event()

    def accept(self, data):
        require(len(data)==11, "需要 Unity 刀尖六自由度跟随帧")
        seq, stamp, clutch, held, x, y, z, *turn = data
        require(type(seq) is int and type(stamp) is int and type(clutch) is int
                and type(held) is bool and all(math.isfinite(v) for v in (x,y,z))
                and .999 < math.hypot(*turn) < 1.001,
                "无效跟随帧")
        age = (ticks()-stamp)/1e7
        require(stamp>=self.session and 0<=age<LEASE, f"目标过期 #{seq} {age*1000:.1f} ms")
        now = clock()
        with self.lock:
            old = self.frame
            if old is None:
                require(seq==1 and not held and clutch==0, "首帧必须松键")
            else:
                delta = (stamp-old[1])/1e7
                elapsed = now-old[5]
                detail = (f"#{old[0]} -> #{seq} 发送间隔 {delta*1000:.3f} ms "
                          f"前帧年龄 {elapsed*1000:.3f} ms 当前延迟 {age*1000:.3f} ms")
                require(seq==old[0]+1, "Unity 帧序号异常 "+detail)
                require(delta>=0, "Unity 时间戳回退 "+detail)
                require(delta<LEASE, "Unity 发送断流 "+detail)
                require(elapsed<LEASE, "管道接收超时 "+detail)
                require(clutch==old[2]+int(held and not old[3]), "离合序号异常")
                if old[3] and not held:
                    self.last_release = (clutch, seq, stamp)
            # Unity UTC ticks may repeat. Sequence orders frames; identical
            # timestamps must never renew the original monotonic deadline.
            origin = old[5] if old and stamp==old[1] else now-age
            self.frame = (seq,stamp,clutch,held,[x,y,z],origin,turn)
        self.changed.set()

    def read(self):
        try:
            buf = b""
            while True:
                part = os.read(sys.stdin.fileno(),4096)
                require(part,"Unity 管道关闭")
                buf += part
                while b"\n" in buf:
                    line,buf = buf.split(b"\n",1)
                    self.accept(json.loads(line.decode("utf-8-sig")))
                require(len(buf)<512,"无效跟随帧长度")
        except Exception as ex:
            with self.lock:
                self.failure = str(ex) or "Unity 输入异常"
            self.changed.set()
            report("[FOLLOW][PIPE]",self.failure,flush=True)

    def latest(self):
        if self.permit:
            self.permit()
        with self.lock:
            require(self.failure is None,self.failure)
            frame = self.frame
        require(frame is not None,"等待 Unity 首帧超时")
        age = clock()-frame[5]
        require(0<=age<LEASE,f"跟随目标断流 #{frame[0]} {age*1000:.1f} ms")
        return frame


class PoseFeed:
    """Existing offline regression fixture. Hardware uses EdgFeedback only."""
    def __init__(self, arm, session, publish, count=0, interval=.02):
        self.arm, self.session, self.publish, self.interval = arm, session, publish, interval
        self.count = count
        self.received = 0.0
        self.sample = None
        self.error = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def run(self):
        try:
            while not self.stop.is_set():
                begin = clock()
                s = self.arm.snapshot()
                s.verify_state()
                with self.lock:
                    self.sample, self.received = s, clock()
                    self.count += 1
                    count = self.count
                if self.publish is not None:
                    self.publish(s.packet(self.session, count))
                delay = self.interval-(clock()-begin)
                if delay > 0:
                    self.stop.wait(delay)
        except BaseException as ex:
            with self.lock:
                self.error = str(ex) or type(ex).__name__

    def current(self):
        with self.lock:
            require(self.error is None, "实机反馈线程异常 "+str(self.error or ""))
            s, received = self.sample, self.received
        require(s is not None, "等待实机反馈")
        require(clock()-received < FEEDBACK_LEASE, "控制柜反馈断流")
        s.verify_state()
        return s

    def close(self):
        self.stop.set()
        self.thread.join(2)


class EdgFeedback:
    """Use the same EDG mode for initialization and teardown."""
    def __init__(self, arm, mode):
        self.arm = arm
        self.mode = mode
        self.local = local_ip()
        self.active = False
        self.last_id = None
        self.received = 0.0
        self.count = 0
        self.timer = None

    def start(self):
        if sys.platform == "win32":
            import ctypes
            timer = ctypes.WinDLL("winmm")
            if timer.timeBeginPeriod(1) == 0:
                self.timer = timer
        self.arm.call("edg_init_extend", True, self.local, EDG_PORT, self.mode)
        self.active = True
        # A cached frame alone is insufficient, even when its pose looks valid.
        deadline = clock()+LEASE
        result = None
        while clock() < deadline:
            pose = self.arm.rc.edg_get_stat(0)
            if not pose or pose[0] != 0:
                result = pose
                time.sleep(.002)
                continue
            result = self.arm.rc.edg_stat_details()
            if result and result[0] == 0:
                self.last_id = self.frame_id(result)
                self.received = clock()
                return
            time.sleep(.002)
        raise RuntimeError(f"EDG 模式 {self.mode} 未收到初始反馈或时间戳: {result}")

    @staticmethod
    def frame_id(result):
        require(isinstance(result,(tuple,list)) and len(result)==2 and result[0]==0,
                f"edg_stat_details 失败: {result}")
        data = result[1]
        require(isinstance(data,(tuple,list)) and len(data)==3 and
                all(isinstance(v,int) for v in data), f"EDG 时间戳格式错误: {data}")
        return tuple(data)  # controller seconds, nanoseconds and frame counter

    def current(self):
        # Read the SDK's UDP cache. Never renew feedback age on a repeated frame.
        return self._read(self.received)

    def after_filter(self,permit):
        """Pre-SERVO only. A blocking configuration call is not an EDG poll."""
        require(self.active and not self.arm.pending,"不能在运动中重新同步 EDG")
        begin=clock()
        # Discard the cache at RPC return. Require the controller timestamp to
        # advance again BEFORE reading the pose. Don't refresh received on a
        # repeated frame or carry the pre-filter sample into SERVO.
        barrier=self.frame_id(self.arm.rc.edg_stat_details())
        require(barrier[:2]>=self.last_id[:2],"切换滤波时 EDG 时间戳回退")
        while True:
            permit()
            frame=self.frame_id(self.arm.rc.edg_stat_details())
            require(clock()-begin<LEASE,"切换滤波后未收到新 EDG 反馈，未进入伺服")
            require(frame[:2]>=barrier[:2],"切换滤波后 EDG 时间戳回退")
            if frame[:2]>barrier[:2]:
                sample=self._read(begin)
                require(sample is not None and self.last_id[:2]>=frame[:2],"切换滤波后 EDG 帧不一致")
                return sample
            time.sleep(.001)

    def _read(self,since):
        now = clock()
        stamp = ticks()
        q, tcp, vel = parse_edg_status_full(self.arm.rc.edg_get_stat(0))
        frame = self.frame_id(self.arm.rc.edg_stat_details())
        gap = clock()-since
        require(gap < LEASE, f"EDG 反馈断流 {gap*1000:.1f} ms · 上帧 {self.last_id} 当前 {frame}")
        if frame == self.last_id:
            return None
        require(frame[:2] >= self.last_id[:2], f"EDG 时间戳回退 {self.last_id} -> {frame}")
        require(vel is not None, "EDG 缺少有效关节速度")
        self.last_id, self.received = frame, now
        self.count += 1
        dq_deg_s = [math.degrees(v) for v in vel]
        idle = max(map(abs, dq_deg_s)) < .3
        # EDG has no power/error bits. Never synthesize an enabled state.
        return Sample(now, stamp, q, tcp, None, idle, dq_deg_s)

    def check_state(self):
        state, error, message = simple_state(self.arm.call("get_robot_status_simple"))
        require(not error, f"控制柜错误 {error} {message}")
        require(state[1] and state[2], f"控制柜未上电或未使能 {state}")

    def close(self):
        try:
            if self.active:
                self.active = False
                self.arm.call("edg_init_extend", False, self.local, EDG_PORT, self.mode)
        finally:
            if self.timer is not None:
                self.timer.timeEndPeriod(1)
                self.timer = None


class TrialDeviation(RuntimeError):
    """An EDG sample failed the same-point comparison before the next send."""


def trial_tracking(sample, history):
    """Allow finite phase lag along the recent path, never independent axis envelopes."""
    # Based on 15:27 command-to-joint alignment. No time allowance accrues
    # during a missed send. Identical holds collapse to the endpoint.
    while history and sample.start-history[0][0]>AB_HISTORY:
        history.popleft()
    require(history,"对照实验缺少近期目标")
    measured=Rotation.from_euler("xyz",sample.tcp[3:])
    for sent,pose,joints in reversed(history):
        if math.dist(sample.tcp[:3],pose[:3])>4:
            continue
        offset=difference(sample.q,joints)
        if offset>5:
            continue
        if (measured*Rotation.from_euler("xyz",pose[3:]).inv()).magnitude()<=math.radians(1.5):
            return offset
    raise TrialDeviation("实验反馈偏离近期同一轨迹点 · 4 mm / 1.5° / 关节 5°")


def trial_fault(arm,group,index,phase,s,frame,history):
    # Run only after abort and teardown. Compare all three errors at ONE sent
    # point, minimizing the worst fraction of its limit. Index was never sent.
    measured=Rotation.from_euler("xyz",s.tcp[3:])
    def errors(entry):
        sent,pose,joints=entry
        mm=math.dist(s.tcp[:3],pose[:3])
        deg=math.degrees((measured*Rotation.from_euler("xyz",pose[3:]).inv()).magnitude())
        joint=difference(s.q,joints)
        return max(mm/4,deg/1.5,joint/5),(s.start-sent)*1000,mm,deg,joint
    best,(_,age,mm,deg,joint)=min(enumerate(map(errors,history)),key=lambda item:item[1][:2])
    matched=index-len(history)+best
    arm.trace.writerow([s.stamp,"ab_fault",round(age,4),group,index,phase,*frame,
                        *history[-1][1],*s.tcp,*s.q,*s.dq_deg_s,mm,deg,joint,matched,*history[best][1]])
    return (f"{group} {phase} 第 {index+1} 点未发 · 反馈偏离轨迹 · 最匹配目标距今 {age:.1f} ms · "
            f"位置 {mm:.3f}/4 mm · 姿态 {deg:.3f}/1.5° · 关节 {joint:.3f}/5°")


def run_nlf_trial(bridge, arm, group, publish, count, alive):
    """One explicitly started diagnostic pass on the aligned SDK session."""
    import nlf_kinematics
    trace=arm.trace if isinstance(arm.trace,SessionTrace) else None
    def permit():
        require(alive(),"Unity disconnected")
        bridge.permit()
        require(bridge.trial==group and clock()-bridge.last < LEASE,"实验许可过期")
        if trace is not None:
            trace.check()

    def gap(p, q):
        angle=(Rotation.from_euler("xyz",p[3:])*Rotation.from_euler("xyz",q[3:]).inv()).magnitude()
        return math.dist(p[:3],q[:3]),math.degrees(angle)

    require(group in ("A","B") and (bridge.trial_anchor is None)==(group=="A"),"实验顺序错误")
    require(SERVO_STEPS==1 and EDG_CONTROL==0 and SERVO_PERIOD==1/nlf_trial.HZ,"实验要求 EDG 0 / 8 ms")
    permit()
    start=arm.snapshot()
    start.check("实验起点",F5_WAIT)
    require(start.idle and difference(start.q,bridge.path[-1])<=.1,"已偏离 F5 姿态，不能起动实验")
    require(arm.frame_ids==(0,0),"本次对照限定工具 0 / 基座 0，禁止自动改坐标系")
    if getattr(bridge,"reuse_a",False):
        ref=bridge.reference
        require(group=="B" and matching_start(ref,start,arm.frame_ids),"起点与历史 A 不符，未启动 B")
        arm.trace.writerow([ticks(),"ab_reference",0,"B",ref.name,ref.sha,nlf_trial.DIGEST])
        report(f"[NLF A/B] 复用 {ref.name} 的完整 A · B 从第 1 点开始",flush=True)
    joint_speed=nlf_trial.JOINT_RATE
    require(all(a<=b for a,b in zip(nlf_trial.LINEAR_LIMITS+nlf_trial.ANGULAR_LIMITS,SERVO_NLF,strict=True)),
            "对照轨迹超出原 NLF 规划范围")
    planned=nlf_kinematics.predict(start.q,start.tcp,LIMITS,joint_speed)
    if trace is not None:
        trace.background()
    arm.trace.writerow([ticks(),"ab_plan",0,group,nlf_trial.DIGEST,
                        *planned.min(axis=0),*planned.max(axis=0)])
    report(f"[NLF A/B] {group} · {nlf_trial.DESCRIPTION} · 关节轨迹已复算 · {nlf_trial.DIGEST[:10]}",flush=True)
    feed=EdgFeedback(arm, EDG_CONTROL)
    entered=restore=finished=False
    deviation=None
    timing_fault=None
    try:
        permit()
        feed.start()
        feed.check_state()
        # Reproduce the pre-SERVO receiving phase of successful F4 sessions.
        # 1.5 s is an empirical preparation time, not a controller-ready flag.
        # No commands here. Keep the existing heartbeat, cancel and mirror live.
        ready_at=clock()
        next_pub=ready_at
        bridge.set_status(f"AB {group} EDG 准备中")
        while True:
            permit()
            s=feed.current()
            if s is None:
                time.sleep(.001)
                continue
            require(s.idle and difference(s.q,start.q)<=.1,"EDG 准备时起点未静止或已改变")
            if s.start>=next_pub:
                count+=1
                publish(s.packet(bridge.session,count))
                next_pub=s.start+1/30
            if s.start-ready_at>=1.5:
                break
            time.sleep(SERVO_PERIOD-.001)
        feed.check_state()
        permit()
        tcp=arm.call("get_actual_tcp_position")
        mm,deg=gap(s.tcp,tcp)
        arm.trace.writerow([ticks(),"ab_prep",round((s.start-ready_at)*1000,3),group,
                            *feed.last_id,mm,deg,*tcp])
        require(mm<=.3 and deg<=.1,"实验 EDG 与当前工具 TCP 不一致")
        require(clock()-s.start<LEASE,"实验准备反馈过期")
        permit()
        before=feed.last_id
        switched=clock()
        bridge.configuring_trial=True
        if group=="A":
            arm.call("servo_move_use_carte_NLF", *SERVO_NLF)
        else:
            restore=True
            arm.call("servo_move_use_none_filter")
        configured=clock()
        permit()
        feed.check_state()
        fresh=feed.after_filter(permit)
        mm,deg=gap(fresh.tcp,start.tcp)
        arm.trace.writerow([ticks(),"ab_filter_sync",round((configured-switched)*1000,3),group,
                            round((clock()-configured)*1000,3),*before,*feed.last_id,mm,deg])
        require(fresh.idle and difference(fresh.q,start.q)<=.1 and mm<=.3 and deg<=.1,
                "切换滤波后实验起点已改变，未进入伺服")
        if group=="B":
            mm,deg=gap(fresh.tcp,bridge.trial_anchor)
            require(mm<=.3 and deg<=.1,"两组起点偏差过大，未进入伺服")
        permit()
        bridge.configuring_trial=False
        entered=True
        arm.call("servo_move_enable",True,True)
        schedule=None
        last_tx=None
        history=deque()
        next_tick=clock()
        next_pub=next_tick
        prev_return=prev_log=prev_end=next_tick
        repeats=0
        verified_hold=False
        index=0
        phase=None
        while index<nlf_trial.N:
            loop=clock()
            delay=next_tick-loop
            if delay>0:
                time.sleep(delay)
            wake=clock()
            permit()
            approved=clock()
            s=feed.current()
            if s is None:
                repeats+=1
                time.sleep(.001)
                continue
            now=clock()
            if schedule is None:
                require(s.idle and difference(s.q,start.q)<=.1,"实验起点未静止或已改变")
                mm,deg=gap(s.tcp,start.tcp)
                require(mm<=.3 and deg<=.1,"EDG 与起点 TCP 不一致")
                if group=="A":
                    bridge.trial_anchor=tuple(s.tcp)
                mm,deg=gap(s.tcp,bridge.trial_anchor)
                require(mm<=.3 and deg<=.1,"两组起点偏差过大，取消对照")
                # Rebase the identical deltas on each measured rest pose. No initial correction step.
                schedule=nlf_trial.targets(s.tcp)
                history.append((s.start,schedule[0],planned[0]))
                arm.trace.writerow([ticks(),"ab_start",0,group,nlf_trial.DIGEST,*s.tcp,*s.q,*arm.frame_ids])
                next_tick=clock()
            phase_now=nlf_trial.POINTS[index][0]
            if phase!=phase_now:
                phase=phase_now
                bridge.set_status(f"AB {group} {phase}")
            if now>=next_pub:
                count+=1
                publish(s.packet(bridge.session,count))
                next_pub=now+1/30
            mirrored=clock()
            cmd=schedule[index]
            require(max(map(abs,s.dq_deg_s))<=joint_speed,"实验关节速度过大")
            # Only the initial stationary baseline has no previous movement.
            # Never send a stale sample, replay skipped ticks, re-enable SERVO
            # or enter a moving phase on the strength of an old permission.
            if (index<nlf_trial.BASELINE and last_tx is not None and
                    (clock()-last_tx)*1000>=AB_CYCLE_MS):
                require(clock()-last_tx<LEASE,"静止段发令中断 ≥1 s")
                mm,deg=gap(s.tcp,schedule[0])
                offset=difference(s.q,start.q)
                require(s.idle and offset<=.1 and mm<=.3 and deg<=.1 and cmd==schedule[0],
                        "静止段间隔异常且起点已改变")
                if not verified_hold:
                    permit()
                    servo=arm.call("is_in_servomove")
                    arm.trace.writerow([ticks(),"ab_hold_check",round((clock()-last_tx)*1000,3),
                                        group,index,servo,*feed.last_id,mm,deg,offset])
                    require(servo==1,"静止段未处于伺服模式，未发送运动段")
                    verified_hold=True
                    # Require another fresh sample after the synchronous query.
                    continue
            else:
                offset=trial_tracking(s,history)
            check_point(s.q)
            checked=clock()
            permit()
            tx=clock()
            dt=0 if last_tx is None else (tx-last_tx)*1000
            age=(tx-s.start)*1000
            send=dt<(LEASE*1000 if verified_hold else AB_CYCLE_MS) and age<AB_CYCLE_MS
            if send:
                arm.pending=True
                arm.call("edg_servo_p",list(cmd),0,1,0)
            returned=clock()
            elapsed=(returned-tx)*1000 if send else 0.
            # Split long cycles without doing diagnostics between timing
            # approval and the SDK call. A rejected point is never replayed.
            if not send or max(dt,age,elapsed)>=AB_SLOW_MS:
                state="unsent" if not send else "sdk_timeout" if elapsed>=AB_CYCLE_MS else "slow"
                marks=(last_tx if last_tx is not None else prev_return,prev_return,prev_log,
                       prev_end,loop,wake,approved,now,mirrored,checked,tx)
                spans=[round((b-a)*1000,4) for a,b in zip(marks,marks[1:])]
                row=[ticks(),"ab_timing",round(dt,4),group,index,phase,state,round(age,4),
                     round(elapsed,4),repeats,*spans,*feed.last_id]
                if state!="slow":
                    timing_fault=row
                    if not send:
                        raise RuntimeError(f"{group} {phase} 第 {index+1} 点未发 · 间隔 {dt:.1f} ms · "
                                           f"反馈年龄 {age:.1f} ms · 发令间隔上限 {LEASE*1000 if verified_hold else AB_CYCLE_MS:g} ms "
                                           f"· 样本上限 {AB_CYCLE_MS:g} ms，不追发")
                    raise RuntimeError(f"{group} {phase} 第 {index+1} 点 EDG 发令超时 {elapsed:.1f} ms")
                arm.trace.writerow(row)
            # EDG measurement precedes the matching send. Keep its independent clock.
            arm.trace.writerow([ticks(),"ab_point",round(dt,4),group,index,phase,*feed.last_id,
                                *cmd,*s.tcp,*s.q,*s.dq_deg_s,round(elapsed,4),round(offset,5)])
            prev_return,prev_log=returned,clock()
            repeats=0
            verified_hold=False
            last_tx=tx
            history.append((tx,cmd,planned[index]))
            index+=1
            # Only query the SDK during the fixed baseline. A successful mode
            # switch alone cannot tell us whether SERVO stayed active.
            if index==nlf_trial.BASELINE//2:
                permit()
                servo=arm.call("is_in_servomove")
                arm.trace.writerow([ticks(),"ab_servo",round((clock()-tx)*1000,3),group,index,servo])
                require(servo==1,f"{group} 静止段未处于伺服模式 · is_in_servomove={servo}，未发送运动段")
            next_tick=max(next_tick+SERVO_PERIOD,tx+SERVO_PERIOD-.001)
            prev_end=clock()
        permit()
        finished=True
    except TrialDeviation as exc:
        deviation=exc
    finally:
        # Restore outside SERVO. If any shutdown call fails, propagate to normal F5 fault handling.
        bridge.configuring_trial=True
        try:
            try:
                if entered and not finished:
                    arm.stop()
            finally:
                if entered:
                    arm.call("servo_move_enable",False,True)
                    arm.pending=False
                if restore:
                    arm.call("servo_move_use_carte_NLF", *SERVO_NLF)
                    restore=False
        finally:
            if restore:
                report("[NLF A/B] 未确认恢复 NLF，请核对控制器状态",flush=True)
            try:
                feed.close()
            finally:
                if timing_fault is not None:
                    arm.trace.writerow(timing_fault)
    if deviation is not None:
        raise TrialDeviation(trial_fault(arm,group,index,phase,s,feed.last_id,history)) from deviation
    arm.trace.writerow([ticks(),"ab_complete",0,group,index,nlf_trial.DIGEST])
    report(f"[NLF A/B] {group} 完成 {index} 点 · 已退出伺服模式",flush=True)
    return count



class TrackingProgress:
    """Request one controller snapshot per sustained loss of TCP motion."""
    def __init__(self):
        self.anchor = None
        self.since = None
        self.reported = False

    def observe(self, now, actual, command):
        # Diagnostic trigger only. Never pause on a stationary pen or clamp
        # a target because it is far from the measured position.
        if math.dist(command,actual) < 1.0:
            self.anchor = None
            self.reported = False
            return False
        if self.anchor is None or math.dist(self.anchor,actual) > .2:
            self.anchor, self.since, self.reported = list(actual), now, False
        if self.reported or now-self.since < .75:
            return False
        self.reported = True
        return True


def inspect_tracking(arm, seq, last_tx, actual, cmd):
    # Keep synchronous queries out of normal ticks. Never re-enable or
    # resume a controller that may have stopped for a physical reason.
    servo = arm.call("is_in_servomove")
    arm.trace.writerow([ticks(),"tracking_check",round((clock()-last_tx)*1000,3),
                        seq,servo,*actual,*cmd])
    require(servo == 1, f"#{seq} 控制柜已退出伺服模式 is_in_servomove={servo}")
    require(clock()-last_tx < LEASE, "查询伺服模式超时")
    status = arm.call("get_motion_status")
    arm.trace.writerow([ticks(),"tracking_status",round((clock()-last_tx)*1000,3),
                        seq,status])
    report(f"[FOLLOW] #{seq} 指令与实测相差 {math.dist(cmd,actual):.2f} mm，"
           f"TCP 持续未动 · servo={servo} MotionStatus={status}",flush=True)
    require(isinstance(status,(list,tuple)) and len(status)>=11,
            f"未知 MotionStatus 格式 {status}")
    for flag, reason in zip(status[7:11], ("暂停","软限位","急停","碰撞")):
        require(not flag, f"#{seq} 控制柜报告{reason}")


class TurnBrake:
    """Taper commanded turns as the pen slows, without a delayed target queue."""
    TICKS = 6
    WINDOW = TICKS*SERVO_PERIOD
    MAX_RATE = math.radians(TURN_SPEED)
    MIN_GAIN = .2  # Keep slow, deliberate turns responsive. Never latch at zero.
    SLEW = (1.-MIN_GAIN)/8  # Blend the gain over at least 8 sends.

    def __init__(self):
        self.poses = deque(maxlen=self.TICKS+1)
        self.peaks = deque()
        self.gain = 1.

    def update(self, raw, now):
        # Use net rotation over several ticks. One duplicated Unity sample
        # is common and should not be treated as a stop.
        if self.poses and not 0 < now-self.poses[-1][0] < self.WINDOW:
            # Do not confuse a gap with renewed motion or instantly release braking.
            self.poses.clear()
            self.peaks.clear()
        self.poses.append((now, raw))
        if len(self.poses) < self.poses.maxlen:
            return self.gain
        start, previous = self.poses[0]
        delta = (raw*previous.inv()).as_rotvec()
        travel = math.hypot(*delta)
        speed = travel/(now-start)
        # A monotonic deque tracks the recent speed peak. Discard the old
        # direction on a clear reversal, even if its peak has not expired.
        while self.peaks and now-self.peaks[0][0] >= TURN_SETTLE:
            self.peaks.popleft()
        if self.peaks and travel > TURN_STILL and float(delta @ self.peaks[0][2]) < 0:
            self.peaks.clear()
        while self.peaks and self.peaks[-1][1] <= speed:
            self.peaks.pop()
        self.peaks.append((now, speed, delta))
        # Only taper below half the recent peak (at most 15 deg/s). A
        # constant slow turn should see unity gain, not a second dead zone.
        peak = min(self.peaks[0][1], self.MAX_RATE)
        onset = .5*peak
        floor = TURN_NOISE/self.WINDOW
        depth = min(1., max(0., (onset-speed)/max(floor, onset-floor)))
        target = 1.-(1.-self.MIN_GAIN)*depth*min(1.,peak/(.5*self.MAX_RATE))
        self.gain += max(-self.SLEW,min(self.SLEW,target-self.gain))
        return self.gain


class TipOrientation:
    """Track relative pen turns in the base frame, independently of tip XYZ."""
    def __init__(self, rpy):
        self.rpy = list(rpy)
        # Unity's turn stays relative to button-down for the entire grip.
        # The stillness gate may re-arm, but must not redefine this reference.
        self.grip = self.current = self.goal = Rotation.from_euler("xyz",rpy)
        self.reference = self.grip
        self.previous = self.planned = self.current
        self.hand = Rotation.identity()
        self.brake = TurnBrake()
        self.still_since = None
        self.still_pose = self.hand
        self.pending_deg = self.dropped_deg = 0.0

    @property
    def rotating(self):
        return self.still_since is not None

    def errors_deg(self, turn, actual_rpy):
        target = Rotation.from_quat(turn) * self.grip
        actual = Rotation.from_euler("xyz", actual_rpy)
        return (math.degrees((target * self.current.inv()).magnitude()),
                math.degrees((self.current * actual.inv()).magnitude()))

    def advance(self, turn, now):
        raw = Rotation.from_quat(turn)
        if not self.rotating:
            # Net turn from clutch-down or the most recent stable pose.
            # Consume the entry angle only in the hand filter, never as a step.
            delta = (raw * self.hand.inv()).as_rotvec()
            angle = math.hypot(*delta)
            if angle <= TURN_ENTRY:
                return self.rpy
            self.hand = Rotation.from_rotvec(delta*(TURN_ENTRY/angle)) * self.hand
            self.reference = self.hand.inv() * self.current
            self.still_pose, self.still_since = raw, now
            noise = 0.0  # first step already excludes the full entry angle
        else:
            if (raw * self.still_pose.inv()).magnitude() > TURN_STILL:
                self.still_pose, self.still_since = raw, now
            elif now-self.still_since >= TURN_SETTLE:
                self.still_since = None
                self.brake = TurnBrake()
                self.hand = raw
                self.previous = self.planned = self.goal = self.current
                self.pending_deg = self.dropped_deg = 0.0
                return self.rpy
            noise = TURN_NOISE
        gain = self.brake.update(raw, now)
        # Measure against the last filtered pose, not the previous sample:
        # intentional small turns accumulate, repeated/noisy frames do not.
        delta = (raw * self.hand.inv()).as_rotvec()
        angle = math.hypot(*delta)
        moving = angle > noise + 1e-10
        if moving:
            travel = angle-noise
            motion = Rotation.from_rotvec(delta*(travel/angle))
            self.hand = motion * self.hand
            # Do not spend a queued step in the old direction on a reversal.
            pending = (self.goal * self.planned.inv()).as_rotvec()
            if float(pending @ delta) < 0:
                self.goal = self.planned
            # Consume the full hand increment now. Apply only its tapered
            # part to the goal so the difference is not replayed at rest.
            if gain < 1.:
                motion = Rotation.from_rotvec(delta*(gain*travel/angle))
            self.goal = motion * self.goal
            # A slow turn has spare angular travel. Ease the deadband's local
            # reference back to the original grip without spending a fast
            # stroke on a mismatch left by an earlier one.
            spare = gain*min(TURN_RECOVERY*travel, TURN_STEP-travel)
            if spare > 0 and self.reference is not self.grip:
                error = (self.grip * self.reference.inv()).as_rotvec()
                gap = math.hypot(*error)
                if gap <= spare:
                    self.reference = self.grip
                else:
                    self.reference = Rotation.from_rotvec(error*(spare/gap)) * self.reference
            # Rate-limit error within the stroke. Reduce the correction
            # smoothly on reversal so it cannot fight the operator's turn.
            offset = (self.hand * self.reference * self.goal.inv()).as_rotvec()
            misalignment = math.hypot(*offset)
            if misalignment > 1e-10:
                opposing = max(0.0, -float(delta @ offset)/(angle*misalignment))
                correction = gain*min(misalignment, .5*travel*(1.0 - .5*opposing**2))
                self.goal = Rotation.from_rotvec(offset*(correction/misalignment)) * self.goal

        # Shrink the pending angle with speed. Without fresh hand motion,
        # spend at most one existing step before the smoother settles.
        step = gain*TURN_STEP
        allowance = gain*(TURN_PENDING - TURN_STEP) if moving else 0.
        center = self.planned
        error = (self.goal * center.inv()).as_rotvec()
        angle = math.hypot(*error)
        self.dropped_deg = math.degrees(max(0.0, angle-step-allowance))
        if angle > step + 1e-12:
            direction = error/angle
            self.planned = Rotation.from_rotvec(direction*step) * center
            if self.dropped_deg > 0:
                self.goal = (Rotation.from_rotvec(direction*allowance) * self.planned
                             if allowance else self.planned)
        else:
            self.planned = self.goal

        # Average the last three plans in the center pose's tangent space.
        # A single repeated Unity sample no longer demands an abrupt stop.
        # No Euler averaging, extrapolation, or queued commands across grips.
        if self.previous is center is self.planned:
            self.pending_deg = 0.0
            if self.current is center:
                return self.rpy
            self.current = center
        else:
            inverse = center.inv()
            back = (self.previous * inverse).as_rotvec()
            ahead = (self.planned * inverse).as_rotvec()
            self.current = Rotation.from_rotvec((back+ahead)/3) * center
            self.previous = center
            self.pending_deg = math.degrees((self.goal * self.current.inv()).magnitude())
        # Choose the nearest equivalent ZYX representation across +/-pi.
        x,y,z = self.current.as_euler("xyz")
        choices = ((x,y,z),(x+math.pi,math.pi-y,z+math.pi))
        def unwrap(angles):
            return [p+math.remainder(a-p,math.tau) for p,a in zip(self.rpy,angles)]
        self.rpy = min(map(unwrap,choices),key=lambda q:math.dist(q,self.rpy))
        return self.rpy


class TranslationGate:
    """Independent radial deadband in the robot base frame (mm)."""
    def __init__(self, anchor):
        self.reference = list(anchor)
        self.hold = list(anchor)
        self.filtered = list(anchor)
        self.still_since = None

    def advance(self, raw, now):
        if self.still_since is None:
            delta = [v-r for v,r in zip(raw,self.reference)]
            distance = math.hypot(*delta)
            if distance <= XYZ_ENTRY:
                return self.hold
            # Consume the entry radius once; never send a 1 mm catch-up step.
            self.offset = [r + d*XYZ_ENTRY/distance - h
                           for r,d,h in zip(self.reference,delta,self.hold)]
            self.still_point, self.still_since = list(raw), now
            noise = 0.0
        else:
            if math.dist(raw,self.still_point) > XYZ_STILL:
                self.still_point, self.still_since = list(raw), now
            elif now-self.still_since >= XYZ_SETTLE:
                self.reference = list(raw)
                self.hold = list(self.filtered)
                self.still_since = None
                return self.hold
            noise = XYZ_NOISE
        delta = [v-o-f for v,o,f in zip(raw,self.offset,self.filtered)]
        distance = math.hypot(*delta)
        if distance > noise:
            self.filtered = [f+d*(1-noise/distance) for f,d in zip(self.filtered,delta)]
        return self.filtered


class CartesianTrajectory:
    """Plan one fixed-duration XYZ segment per send. Never replay a missed tick."""
    def __init__(self, actual, period=SERVO_PERIOD):
        self.period = period
        self.position = list(actual)
        self.velocity = [0.0]*3
        self.gaps = deque([(0.0, tuple(actual))]*4, maxlen=4)

    def advance(self, target):
        # Only the initial pose comes from EDG. Clipping each new target to
        # a moving feedback sphere introduces abrupt changes in velocity.
        dt = self.period
        delta = [t-p for t,p in zip(target,self.position)]
        distance = math.hypot(*delta)
        # Estimate closing distance per send over four ticks. Reserve up to
        # two ticks for a turn, but never remove more than half the gap.
        # Once the target is stationary, taper this margin to at most 10%
        # so early braking doesn't prolong the final approach.
        old_gap, old_target = self.gaps[0]
        closing = max(0.0, (old_gap-distance)/len(self.gaps))
        moved = math.dist(old_target, target)
        self.gaps.append((distance, tuple(target)))
        braking_distance = distance - min(.5*distance, 2*closing, moved+.1*distance)
        dv = SERVO_ACCEL*dt
        brake = math.sqrt(2*SERVO_ACCEL*braking_distance + (.5*dv)**2) - .5*dv
        speed = min(SERVO_MAX_SPEED, distance/(3*dt), brake)
        desired = [d*speed/distance for d in delta] if distance else [0.0]*3
        change = [v-u for v,u in zip(desired,self.velocity)]
        scale = dv/max(dv, math.hypot(*change))
        velocity = [u+scale*d for u,d in zip(self.velocity,change)]
        # Stop at the closest point on this segment, including oblique turns.
        # Never coast away from a stationary or reversed target.
        travel_sq = sum(v*v for v in velocity)*dt*dt
        along = sum(v*d for v,d in zip(velocity,delta))*dt
        if along <= 0:
            velocity = [0.0]*3
        elif travel_sq > along:
            velocity = [v*along/travel_sq for v in velocity]
        self.position = [p+v*dt for p,v in zip(self.position,velocity)]
        self.velocity = velocity
        return self.position


def follow_session(arm, session, stream=None, count=0, publish=None, parent_alive=lambda:True):
    standalone = stream is None
    if standalone:
        stream = FollowInput(session)
        threading.Thread(target=stream.read,daemon=True).start()
        report("FOLLOW_READY",session,flush=True)
        stream.changed.wait(10)

    def alive():
        require(parent_alive(),"Unity disconnected")
        stream.latest()
        return True

    feedback_sock = None
    if publish is None:
        feedback_sock = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        publish = lambda data: feedback_sock.sendto(data,(LOOPBACK,25077))

    mock = isinstance(arm.rc, Mock)
    feed = None
    active = None
    release_trace = None
    last_tx = trajectory = progress = orientation = anchor = None
    report_at = next_pub = next_health = 0.0
    mirror_count = count

    def release_if_needed(frame):
        nonlocal active, last_tx, trajectory, next_health, release_trace
        seq,_,clutch,held,_,_,_ = frame
        if active is None or (held and clutch==active):
            return False
        # Exit before logging. Never flush a trajectory or issue a final target.
        old = active
        noticed, noticed_ticks = clock(), ticks()
        arm.call("servo_move_enable",False,True)
        active = last_tx = trajectory = None
        next_health = 0.0
        arm.pending = False
        release_trace = (old, noticed)
        edge = stream.last_release
        edge_seq, edge_stamp = edge[1:] if edge and edge[0] == old else (None, None)
        arm.trace.writerow([ticks(), "follow_release", round((clock()-noticed)*1000,3),
                            old, noticed_ticks, edge_seq, edge_stamp, seq])
        report(f"[FOLLOW] #{seq} 松键，已退出伺服运动模式 · 未下使能 · 不补发旧目标",flush=True)
        return True

    try:
        alive()
        if standalone:
            arm.startup(alignment=True,alive=alive)
            alive()
            arm.prepare()
            arm.verify_snapshot(alive)
            require(not stream.latest()[3],"请松键等待首帧")
        else:
            report("[F4] 沿用 F5 使能和实机反馈会话",flush=True)
        period = SERVO_PERIOD
        if mock:
            feed = PoseFeed(Arm(Mock(), NullTrace()), session, publish, count).start()
        else:
            feed = EdgFeedback(arm, EDG_CONTROL)
            feed.start()
            report(f"[FOLLOW] 单连接 edg_servo_p · 笛卡尔 NLF {SERVO_NLF} · EDG 模式 {feed.mode} {feed.local}:{EDG_PORT} · "
                   f"周期 {period*1000:.0f} ms",flush=True)
        # Use only the existing F5 snapshot. A configured tool need not be the blade.
        ids = arm.frame_ids
        tool = ("工具号未记录" if ids is None else
                "工具 0（法兰）" if ids[0] == 0 else f"工具 {ids[0]}（刀尖标定待核对）")
        report(f"[FOLLOW] 等待笔键或空格 · {tool} · 相对 XYZ 和姿态", flush=True)
        next_tick = clock()
        while True:
            delay = next_tick-clock()
            if delay > 0:
                time.sleep(delay)
            require(parent_alive(),"Unity disconnected")
            frame = stream.latest()
            if release_if_needed(frame):
                continue
            # EDG reports pose, not power or error bits. Check those by RPC
            # outside active motion. While moving, check each edg_servo_p response
            # and enforce the controller frame and Unity input deadlines.
            if not mock and active is None and clock() >= next_health:
                feed.check_state()
                next_health = clock()+.12
            begin = clock()
            s = feed.current()
            read_ms = (clock()-begin)*1000
            if s is None:
                # UDP cache has not advanced. Do not issue another move or
                # republish a fresh timestamp for the same frame.
                time.sleep(.001)
                continue
            if not mock and clock() >= next_pub:
                mirror_count += 1
                publish(s.packet(session,mirror_count))
                next_pub = clock()+1/30
            frame = stream.latest()
            if release_if_needed(frame):
                continue
            seq,stamp,clutch,held,displacement,_,turn = frame
            if active is None:
                # Observe existing EDG samples only. No extra reads, waiting or
                # changes to re-entry. The blocking exit can hide initial motion.
                if release_trace is not None and not mock:
                    old, noticed = release_trace
                    elapsed_ms = (s.start-noticed)*1000
                    if elapsed_ms > 1000:
                        release_trace = None
                    else:
                        arm.trace.writerow([s.stamp, "release_pose", round(elapsed_ms,3),
                                            old, *feed.last_id, *s.tcp, *s.q, *s.dq_deg_s])
                if not held or not s.idle:
                    next_tick = clock()+period
                    continue
                if not mock:
                    feed.check_state()
                    # Agreement alone cannot identify the blade tip. With tool
                    # 0 both sources can agree at the flange.
                    tcp = arm.call("get_actual_tcp_position")
                    require(math.dist(tcp[:3],s.tcp[:3]) <= 1.0 and
                            (Rotation.from_euler("xyz",tcp[3:]).inv() *
                             Rotation.from_euler("xyz",s.tcp[3:])).magnitude() <= .01,
                            "EDG 位姿与当前工具 TCP 不一致，请核对刀尖工具坐标系")
                    # Must succeed outside SERVO, before each new clutch.
                    arm.call("servo_move_use_carte_NLF", *SERVO_NLF)
                # Recheck the clutch after any blocking call before mode entry.
                require(parent_alive(),"Unity disconnected")
                current = stream.latest()
                if not current[3] or current[2] != clutch:
                    continue
                active = clutch
                release_trace = None
                arm.call("servo_move_enable",True,True)
                # Reset both the position and orientation references on re-grip.
                next_tick = clock()
                continue

            require(parent_alive(),"Unity disconnected")
            now = clock()
            gap_ms = 0.0 if last_tx is None else (now-last_tx)*1000
            require(gap_ms < LEASE*1000,f"edg_servo_p 断流 {gap_ms:.1f} ms")
            require(now-s.start < LEASE,"跟随反馈过期")
            actual = s.tcp[:3]
            if trajectory is None:
                require(s.idle, "起点未静止")
                anchor = list(actual)
                translation = TranslationGate(anchor)
                trajectory = CartesianTrajectory(anchor,period)
                progress = TrackingProgress()
                orientation = TipOrientation(s.tcp[3:])
                xyz = anchor
                rpy = orientation.rpy
                cmd = trajectory.position
            else:
                xyz = [p+d for p,d in zip(anchor,displacement)]
                cmd = trajectory.advance(translation.advance(xyz,now))
                rpy = orientation.advance(turn,now)
            # A release or new grip can arrive while planning the current pose.
            # Do not submit the old grip's just-computed command in that case.
            if release_if_needed(stream.latest()):
                continue
            arm.pending = True
            target_ms = (ticks()-stamp)/10000
            last_tx = clock()
            arm.call("edg_servo_p",cmd+rpy,0,SERVO_STEPS,0)
            servo_ms = (clock()-last_tx)*1000
            require(servo_ms < LEASE*1000,f"edg_servo_p 调用超时 {servo_ms:.1f} ms")
            # Preserve phase for normal scheduler jitter. After an overrun,
            # start a new period instead of issuing a burst of catch-up points.
            next_tick = max(next_tick+period, last_tx+period-.001)
            arm.trace.writerow([ticks(),"follow_timing",round(target_ms,3),seq,
                                round(read_ms,3),round(servo_ms,3),round(gap_ms,3)])
            frame_id = () if mock else feed.last_id
            # Pending and dropped angles (degrees), then the rotation gate.
            row = [ticks(),"follow",gap_ms,seq,stamp,clutch,None,
                   *xyz,*s.tcp,*cmd,*frame_id,*turn,*rpy,
                   orientation.pending_deg,orientation.dropped_deg,int(orientation.rotating)]
            # Keep the first 32 EDG columns stable. Append J1..J6 (deg), then
            # dJ1..dJ6 (deg/s) from the very same edg_get_stat result as TCP.
            if s.dq_deg_s is not None:
                row.extend(s.q)
                row.extend(s.dq_deg_s)
                # Column 44 (zero-based), after all historical EDG fields.
                row.append(round(orientation.brake.gain, 6))
            arm.trace.writerow(row)
            if release_if_needed(stream.latest()):
                continue
            if not mock and progress.observe(now,actual,cmd):
                inspect_tracking(arm,seq,last_tx,actual,cmd)
                # Reload the clutch, goal and EDG frame after blocking calls.
                continue
            if clock()>=report_at:
                hand_error, servo_error = orientation.errors_deg(turn, s.tcp[3:])
                report(f"[FOLLOW] RX {feed.count} TX #{seq} "
                       f"姿态{'跟随' if orientation.rotating else '保持'} 减速倍率 {orientation.brake.gain:.2f} "
                       f"笔→指令 {hand_error:.2f}° 指令→回报 {servo_error:.2f}° "
                       f"位置 笔→指令 {math.dist(xyz,cmd):.2f} mm 指令→回报 {math.dist(cmd,actual):.2f} mm "
                       f"笔→回报 {math.dist(xyz,actual):.2f} mm 反馈读取 {read_ms:.2f} ms "
                       f"目标年龄 {target_ms:.1f} ms edg_servo_p {servo_ms:.1f} ms "
                       f"指令间隔 {gap_ms:.1f} ms",flush=True)
                report_at = clock()+.5
    except BaseException as ex:
        report("[FOLLOW][STOP]",ex,flush=True)
        if str(ex)!="Unity 管道关闭":
            raise
    finally:
        try:
            if active is not None:
                try:
                    arm.stop()
                finally:
                    arm.call("servo_move_enable",False,True)
        finally:
            try:
                if feed is not None:
                    feed.close()
            finally:
                if feedback_sock is not None:
                    feedback_sock.close()


def real_session(mode,arm,delta,unity=False,reference=None):
    if mode=="demo":
        demo(arm,delta)
        return
    if mode == "startup":
        arm.startup()
        return
    if mode == "check":
        state = arm.state()
        print("控制柜反馈  急停 %d  本体上电 %d  伺服使能 %d" % state)
        if not state[1]:
            print("当前本体未上电。菜单 4 为现场上电与使能。")
            return
        arm.read_coordinates()
        spans=[]
        for _ in range(40):
            s=arm.read()
            spans.append(clock()-s.start)
            if len(spans)==1:
                print("急停/上电/使能",s.state,"关节 °",s.q,"TCP mm/rad",s.tcp,"空闲",s.idle)
            time.sleep(.02)
        print("40 次完整采样最大耗时 %.1f ms" % (max(spans)*1000))
        require(max(spans) < LEASE,"采样超时，请检查 Logs 下的 SDK 分项耗时")
        return
    require(mode=="align","未知模式")
    closed=threading.Event()
    if unity:
        def watch_parent():
            try:
                os.read(sys.stdin.fileno(),1)
            finally:
                closed.set()
        threading.Thread(target=watch_parent,daemon=True).start()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as server:
        server.bind((LOOPBACK,25078))
        if not unity:
            require(input("单次实机 MoveJ · 上电、使能，断网停止 500 ms。确认输入 ALIGN > ")=="ALIGN","cancelled")
        require(not closed.is_set(),"Unity disconnected")
        arm.startup(alignment=True,alive=lambda: not closed.is_set())
        require(not closed.is_set(),"Unity disconnected")
        arm.prepare()
        arm.verify_snapshot(lambda: not closed.is_set(),timeout=F5_WAIT)
        bridge=Bridge(server,ticks())
        print("等待 Unity F5 单次 MoveJ",flush=True)
        bridge.run(arm,lambda data:server.sendto(data,(LOOPBACK,25077)),lambda: not closed.is_set(),reference)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("mode",nargs="?",default="offline",choices=["offline","check","demo","align","startup","menu","follow"])
    parser.add_argument("--real",action="store_true")
    parser.add_argument("--delta",type=float)
    parser.add_argument("--unity",action="store_true")
    parser.add_argument("--session",type=int)
    args=parser.parse_args()
    if args.mode=="follow":
        require(args.real and args.unity and args.session and 0<=ticks()-args.session<150000000,
                "跟随仅允许 Unity 发起")
    require(not args.unity or (args.mode in ("align","follow") and args.real), "invalid Unity mode")
    if args.mode=="menu":
        print("Zu7  |  0 离线模拟   1 实机只读   2 实机 J6 单次验证   3 Unity F5 单次 MoveJ   4 上电、使能并读取 TCP")
        choice=input("选择模式，直接回车为离线模拟 > ").strip() or "0"
        require(choice in ("0","1","2","3","4"),"已退出")
        args.mode=("offline","check","demo","align","startup")[int(choice)]
        args.real=choice!="0"
        if choice=="2":
            args.delta=float(input("输入现场选定的 J6 变化量，带方向，绝对值 0.2～0.5 度 > "))
    if args.mode=="offline":
        require(not args.real,"offline cannot use --real")
        print("内存模拟 · 无硬件")
        demo(Arm(Mock(),NullTrace()),.5)
        return
    require(args.real,"real mode requires --real")
    if args.mode=="demo":
        require(args.delta is not None and .2<=abs(args.delta)<=.5,"select signed J6 --delta first")
    import ctypes
    kernel=ctypes.WinDLL("kernel32",use_last_error=True)
    kernel.CreateMutexW.restype=ctypes.c_void_p
    kernel.CreateMutexW.argtypes=[ctypes.c_void_p,ctypes.c_bool,ctypes.c_wchar_p]
    mutex=kernel.CreateMutexW(None,False,r"Local\JakaZu7Pose25077")
    require(mutex and ctypes.get_last_error()!=183,"旧 ReadPose 或另一个 Zu7 会话正在运行，请先退出")
    logs=HERE/"Logs"
    logs.mkdir(exist_ok=True)
    reference=None
    if args.mode=="align" and args.unity:
        # Before opening the SDK or starting watchdogs. Never scan during control.
        import nlf_reference
        reference=nlf_reference.latest(logs,SERVO_NLF)
    file=logs/(time.strftime("%Y%m%d_%H%M%S")+f"_{args.mode}_{os.getpid()}.csv")
    print("控制柜",IP,"记录",file)
    with file.open("x",encoding="utf-8",newline="",buffering=1) as out, SessionTrace(csv.writer(out)) as trace:
        trace.writerow(["utc_ticks","call","elapsed_ms","code_or_state","values..."])
        arm=Arm(live_rc(),trace)
        arm.connect()
        try:
            if args.mode=="follow":
                follow_session(arm,args.session)
            else:
                real_session(args.mode,arm,args.delta,args.unity,reference)
        finally:
            import signal
            previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
            try:
                arm.finish(args.mode)
            finally:
                signal.signal(signal.SIGINT, previous)


class NullTrace:
    def writerow(self,row):
        pass


if __name__=="__main__":
    try:
        main()
    except (Exception,KeyboardInterrupt) as exc:
        print("停止 ·", str(exc) or "用户取消",file=sys.stderr)
        sys.exit(1)
