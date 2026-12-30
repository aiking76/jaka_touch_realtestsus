"""Hardware-free regression tests. All network tests bind only random loopback ports."""
import json
import math
import socket
import struct
import threading
import time
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import analyze_hold as analysis
import analyze_touch
import zu7 as z


def packet(kind, points=(), session=42):
    data = z.HEADER.pack(z.MAGIC, session, kind, z.ticks())
    if kind == 0:
        data += struct.pack("<i",len(points)) + b"".join(z.POINT.pack(*p) for p in points)
    return data


class Tests(unittest.TestCase):
    def setUp(self):
        self.rc = z.Mock()
        self.arm = z.Arm(self.rc,z.NullTrace())
        self.q = self.rc.q.copy()

    def test_closed_unity_pipe_still_disables(self):
        from unittest.mock import patch
        with patch("builtins.print", side_effect=BrokenPipeError()):
            self.arm.finish("align")
        self.assertEqual(self.rc.disables,1)
        self.assertTrue(self.arm.disabled_verified)

    def test_recorded_feedback_timing(self):
        from unittest.mock import patch
        now = 0
        call = self.arm.call
        def timed(name,*args):
            nonlocal now
            now += durations[name]
            return call(name,*args)
        self.arm.call = timed
        with patch.object(z,"clock",lambda: now/1000), patch.object(z,"ticks",lambda: round(now*10000)):
            frames=[]
            for state,joint,tcp,idle in [(76.027,15.46,16.05,62.062),(77.483,15.837,15.83,63.004)]:
                durations=dict(get_robot_state=state,get_joint_position=joint,get_tcp_position=tcp,is_in_pos=idle)
                sample=self.arm.read()
                sample.check()
                self.assertAlmostEqual((z.ticks()-sample.stamp)/10000,joint+tcp)
                frames.append(sample)
            self.assertGreater(now,250)
            self.assertLess((z.ticks()-frames[0].stamp)/10000,250)
            durations["get_robot_state"]=1000
            with self.assertRaisesRegex(RuntimeError,"stale"):
                self.arm.read().check()

    def test_snapshot_schema_and_units(self):
        self.arm.verify_snapshot()
        original=self.rc.get_robot_status
        for index,value in [(19,[1]*6),(18,[1]*6),(23,1),(22,0),(5,1),(1,0)]:
            _,data=original()
            data[index]=value
            self.rc.get_robot_status=lambda: (0,data)
            with self.assertRaises(RuntimeError):
                self.arm.verify_snapshot()
        self.assertEqual(self.rc.moves,0)

    def test_startup_poll(self):
        from unittest.mock import patch
        old=self.arm.read()
        old.start-=1.018
        with patch.object(self.arm,"read",side_effect=[old,self.arm.read()]) as read:
            self.arm.verify_snapshot()
            self.assertEqual(read.call_count,2)
        with patch.object(self.arm,"read",return_value=old):
            with self.assertRaisesRegex(RuntimeError,"startup feedback timeout"):
                self.arm.verify_snapshot()
        self.assertEqual(self.rc.moves,0)

    def replay_bridge(self,move_ms,status_ms,initial=(),expect_issue=True):
        from unittest.mock import Mock,patch
        now=0
        rc=z.Mock()
        arm=z.Arm(rc,z.NullTrace())
        bridge=z.Bridge(Mock(),42)
        bridge.worker=Mock()
        bridge.client=("127.0.0.1",1)
        bridge.path=[rc.q.copy(),rc.q[:5]+[rc.q[5]+.3]]
        frames=[]
        initial=iter(initial)
        call=arm.call
        def timed(name,*args):
            nonlocal now
            if name=="joint_move_extend":
                # A slow pre-command snapshot must be refreshed, not acted on.
                self.assertLess(now-frames[-1],1000)
            now+={"joint_move_extend":move_ms,"get_robot_status":next(initial,status_ms) if name=="get_robot_status" else 0,
                  "get_joint_position":15.209,"get_tcp_position":15.073}.get(name,0)
            bridge.last=now/1000
            return call(name,*args)
        arm.call=timed
        class Held(Exception):
            pass
        def emit(payload):
            if bridge.status=="HOLD":
                raise Held()
            fields=payload.split(b",")
            self.assertEqual(int(fields[3]),len(frames)+1)
            if frames:
                self.assertLess(now-frames[-1],5000)
            self.assertLess(now-int(fields[4])/10000,5000)
            frames.append(int(fields[4])/10000)
        with patch.object(z,"clock",lambda:now/1000),patch.object(z,"ticks",lambda:round(now*10000)),patch.object(bridge.quit,"wait"):
            try:
                bridge.run(arm,emit)
            except Held:
                self.assertEqual(rc.disables,0)
                arm.finish("align")
            except RuntimeError:
                self.assertEqual(rc.aborts,int(expect_issue))
                self.assertEqual(rc.moves,int(expect_issue))
                raise
        self.assertEqual(rc.moves,1)
        self.assertEqual(rc.disables,1)
        self.assertGreater(len(frames),4)

    def test_move_poll_jitter(self):
        # Old serial read took 217.063ms. Combined status latency is simulated.
        for move,status in [(123.368,77),(124,80),(140,68),(155,52)]:
            self.assertGreater(move+217.063,250)
            self.replay_bridge(move,status)

    def test_f5_recorded_submission(self):
        self.replay_bridge(125.511,31.112,initial=(20.204,106.646))

    def test_stale_start_never_issues(self):
        self.replay_bridge(125.511,31,initial=(20,251,31))
        self.replay_bridge(125.511,31,initial=(20,1001,31))
        with self.assertRaisesRegex(RuntimeError,"stale"):
            self.replay_bridge(125.511,31,initial=(20,5000),expect_issue=False)

    def test_poll_real_gap_aborts(self):
        # 20:55:02 F5 status read and a multi-second delay while moving.
        for delay in (250.695, 4900):
            self.replay_bridge(125,31,initial=(20,70,delay))
        self.replay_bridge(125,31,initial=(20,70,31,4900))  # delayed arrival
        with self.assertRaisesRegex(RuntimeError,"stale"):
            self.replay_bridge(125,31,initial=(20,70,5000))

    def test_f5_delayed_reply_does_not_resubmit(self):
        self.replay_bridge(1200,31)
        with self.assertRaisesRegex(RuntimeError,"joint_move_extend timeout"):
            self.replay_bridge(5000,31)

    def test_f5_queued_heartbeats_preserve_send_times(self):
        from unittest.mock import Mock, patch
        addr=("127.0.0.1",1)
        base=10**10
        with patch.object(z,"ticks",return_value=base+2*10**7), patch.object(z,"clock",return_value=2.0):
            for times, expected in ((range(40,2001,40),None),
                                    (range(40,681,40),"heartbeat timeout"),
                                    ([40,80,120,400,440,1440],"heartbeat gap")):
                sock=Mock()
                bridge=z.Bridge(sock,42)
                bridge.client,bridge.sent=addr,base
                frames=[(z.HEADER.pack(z.MAGIC,42,1,base+ms*10000),addr) for ms in times]
                sock.recvfrom.side_effect=frames+[BlockingIOError()]
                if expected:
                    with self.assertRaisesRegex(RuntimeError,expected):
                        bridge.permit()
                else:
                    bridge.permit()
                    self.assertEqual(bridge.last,2.0)

    def test_explicit_tcp(self):
        from unittest.mock import Mock
        rc = Mock()
        rc.login.return_value = (0,)
        z.Arm(rc, z.NullTrace()).connect()
        rc.login.assert_called_once_with(0)

    def test_startup(self):
        calls=[]
        state=[0,0,0]
        self.rc.get_robot_state=lambda: (0,state)
        def change(index):
            calls.append(index)
            state[index]=1
            return (0,)
        def read_tcp():
            calls.append("tcp")
            return 0,[1,2,3,0,0,0]
        self.rc.get_tcp_position=read_tcp
        self.rc.get_joint_position=lambda: self.fail("unexpected joint read")
        self.rc.power_on=lambda: change(1)
        self.rc.enable_robot=lambda: change(2)
        z.real_session("check",self.arm,None)
        self.assertEqual(calls,[])
        from unittest.mock import patch
        with patch("builtins.input", side_effect=AssertionError("unexpected prompt")):
            z.real_session("startup",self.arm,None)
        self.arm.startup()
        self.assertEqual(calls,[1,2,"tcp","tcp"])
        self.assertEqual(self.rc.moves,0)

    def test_finish(self):
        for mode in ("startup","demo","align","check"):
            calls=[]
            self.rc.get_robot_state=lambda: (0,(0,1,int("disable" not in calls)))
            self.rc.disable_robot=lambda: (calls.append("disable") or (0,))
            self.arm.disconnect=lambda: calls.append("logout")
            self.arm.finish(mode)
            expected=["logout"] if mode=="check" else ["disable","logout"]
            self.assertEqual(calls,expected)

    def test_abort_error_still_disables(self):
        calls=[]
        self.arm.pending=True
        self.rc.motion_abort=lambda: (-5,)
        self.rc.get_robot_state=lambda: (0,(0,1,int(not calls)))
        self.rc.disable_robot=lambda: (calls.append("disable") or (0,))
        self.arm.disconnect=lambda: calls.append("logout")
        with self.assertRaisesRegex(RuntimeError,"-5"):
            self.arm.finish("align")
        self.assertEqual(calls,["disable","logout"])

    def test_startup_guard(self):
        self.rc.get_robot_state=lambda: (0,(1,0,0))
        with self.assertRaisesRegex(RuntimeError,"急停"):
            self.arm.startup()
        self.rc.get_robot_state=lambda: (0,(0,1,0))
        self.rc.enable_robot=lambda: (-8,)
        with self.assertRaisesRegex(RuntimeError,"-8"):
            self.arm.startup()
        self.rc.get_robot_state=lambda: (0,(0,1,1))
        self.rc.get_joint_position=lambda: (0,[0]*6)
        with self.assertRaisesRegex(RuntimeError,"六轴全零"):
            self.arm.read()

    def test_reader_rejects_sdk_error(self):
        self.rc.get_joint_position=lambda: (-7,)
        with self.assertRaisesRegex(RuntimeError,"-7"):
            self.arm.read()

    def test_reject_bad_path(self):
        for v in [float('nan'),float('inf'),361,-361, -179]:
            with self.assertRaises(RuntimeError):
                z.validate(packet(0,[self.q,self.q[:5]+[v]]))
        self.assertEqual(self.rc.moves,0)

    def test_preflight(self):
        for state in [(1,1,1),(0,0,0),(0,1,0)]:
            self.rc.get_robot_state=lambda: (0,state)
            with self.assertRaises(RuntimeError):
                z.demo(self.arm,.5)
        self.assertEqual(self.rc.moves,0)

    def test_stale_start(self):
        move=z.Motion([self.q,self.q],1)
        self.rc.q[0]+=1
        with self.assertRaises(RuntimeError):
            move.advance(self.arm,self.arm.read(),lambda: None)
        self.assertEqual(self.rc.moves,0)

    def test_slow_read(self):
        read=self.rc.get_joint_position
        def delayed():
            time.sleep(1.02)
            return read()
        self.rc.get_joint_position=delayed
        with self.assertRaisesRegex(RuntimeError,"stale"):
            z.demo(self.arm,.5)
        self.assertEqual(self.rc.moves,0)

    def test_slow_move_aborts(self):
        issue=self.rc.joint_move_extend
        def delayed(*args):
            result=issue(*args)
            time.sleep(1.02)
            return result
        self.rc.joint_move_extend=delayed
        with self.assertRaisesRegex(RuntimeError,"joint_move_extend timeout"):
            try:
                z.demo(self.arm,.5)
            finally:
                self.arm.stop()
        self.assertEqual((self.rc.moves,self.rc.aborts),(1,1))

    def test_move_return_code(self):
        self.rc.joint_move_extend=lambda *args: (-12,)
        with self.assertRaisesRegex(RuntimeError,"-12"):
            try:
                z.demo(self.arm,.5)
            finally:
                self.arm.stop()
        self.assertEqual(self.rc.aborts,1)

    def test_reject_old_segments(self):
        data=packet(0,[self.q[:5]+[self.q[5]+.1*i] for i in range(209)])
        with self.assertRaises(RuntimeError):
            z.validate(data)

    def test_single_move(self):
        goal=self.q[:5]+[215.873]
        path=z.validate(packet(0,[self.q,goal]))
        move=z.Motion(path,5)
        move.advance(self.arm,self.arm.read(),lambda:None)
        self.assertEqual(self.rc.moves,1)
        self.assertAlmostEqual(self.rc.target[5],215.873,places=4)
        move.begin-=5
        self.assertFalse(move.advance(self.arm,self.arm.read(),lambda:None))
        self.assertEqual(self.rc.moves,1)

    def test_release_during_planning_and_new_anchor(self):
        # Stub both the SDK and the EDG reader. No connection or hardware.
        from types import SimpleNamespace
        from unittest.mock import patch
        from contextlib import redirect_stdout
        import io
        class End(Exception):
            pass
        stream = z.FollowInput(42)
        events, poses, rows = [], [], []
        def input_frame(seq, grip, held):
            stream.accept([seq,z.ticks(),grip,held,9,0,0,0,0,0,1])
        input_frame(1,0,False)
        input_frame(2,1,True)
        def call(name,*args):
            if name=="servo_move_enable":
                events.append(args)
            elif name=="edg_servo_p":
                poses.append(args[0])
                events.append("send")
            elif name=="get_actual_tcp_position":
                return pose
            else:
                self.assertEqual(name,"servo_move_use_carte_NLF")
        arm=SimpleNamespace(rc=object(), call=call, trace=SimpleNamespace(writerow=rows.append),
                            frame_ids=(0,0))
        def plan(*args):
            input_frame(3,1,False)
            return [999,999,999]  # must not reach the sender
        pose=[10.,0.,0.,0.,0.,0.]
        def current():
            feed.count+=1
            n=feed.count
            if n==4:
                pose[0]=12.
            if n==5:
                input_frame(4,2,True)
            if n==7:
                input_frame(5,2,False)
            if n==8:
                raise End()
            feed.last_id=(100,n*8000000,n)
            return z.Sample(z.clock(),z.ticks(),self.q,pose.copy(),None,True,[0.]*6)
        with patch.object(z,"EdgFeedback") as cls, patch.object(
                z.CartesianTrajectory,"advance",plan), patch.object(z,"report"):
            feed=cls.return_value
            feed.count=0
            feed.current.side_effect=current
            with self.assertRaises(End):
                z.follow_session(arm,42,stream,publish=lambda packet:None)
        self.assertEqual(events,[(True,True),"send",(False,True)]*2)
        self.assertEqual([p[0] for p in poses],[10.,12.])
        edge=[r for r in rows if r[1]=="follow_release"]
        self.assertEqual([r[5] for r in edge],[3,5])
        tail=[r for r in rows if r[1]=="release_pose"]
        self.assertEqual([r[3] for r in tail],[1,1])
        self.assertTrue(all(len(r)==25 for r in tail))
        last=next(r for r in rows if r[1]=="follow")
        with redirect_stdout(io.StringIO()) as text:
            analysis.release_report(last,edge[0],tail)
        self.assertIn("最大位移 2.000 mm",text.getvalue())
        self.assertIn("0.000 → 2.000 mm",text.getvalue())

    def test_rapid_regrip_retains_release_edge(self):
        stream=z.FollowInput(42)
        for i,(grip,held) in enumerate([(0,False),(1,True),(1,False),(2,True)],1):
            stream.accept([i,z.ticks(),grip,held,0,0,0,0,0,0,1])
        self.assertEqual(stream.latest()[2:4],(2,True))
        self.assertEqual(stream.last_release[:2],(1,3))

    def run_udp(self,case):
        class EndTest(Exception):
            pass
        replies=[]
        frames=[]
        errors=[]
        done=threading.Event()
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as srv, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as ui:
            srv.bind(('127.0.0.1',0))
            ui.connect(srv.getsockname())
            ui.settimeout(2)
            bridge=z.Bridge(srv,42)
            def publish(row):
                frames.append(row)
                if done.is_set():
                    raise EndTest()
            def run():
                try:
                    bridge.run(self.arm,publish)
                except EndTest:
                    pass
                except Exception as exc:
                    errors.append(str(exc))
            worker=threading.Thread(target=run,daemon=True)
            worker.start()
            try:
                ui.send(packet(3))
                self.assertEqual(ui.recv(256),b"READY")
                points=[self.q,self.q[:5]+[self.q[5]+1.5]]
                ui.send(packet(0,points))
                self.assertEqual(ui.recv(256),b"ACCEPTED")
                until=time.monotonic()+4
                while time.monotonic()<until:
                    if case in ("ok","handoff"):
                        ui.send(packet(1))
                    reply=ui.recv(256)
                    replies.append(reply)
                    if reply.startswith(b"RUN") and case=='cancel':
                        ui.send(packet(2))
                    if reply==b"HOLD" or reply.startswith(b"FAULT"):
                        break
                    time.sleep(.04)
                if case in ("ok","handoff"):
                    self.assertIn(b"HOLD",replies)
                    self.assertEqual(self.rc.moves,1)
                    self.assertEqual(self.rc.disables,0)
                    if case=="handoff":
                        calls=[]
                        self.rc.servo_move_enable=lambda on,block:(calls.append(on) or (0,))
                        self.rc.edg_servo_p=lambda pose,mode,steps,index:(calls.append((mode,steps,index)) or (0,))
                        for seq in range(1,13):
                            stamp=z.ticks()
                            frame=[seq,stamp,int(seq>=4),4<=seq<=8,0,0,0,0,0,0,1]
                            ui.send(z.HEADER.pack(z.MAGIC,42,4,stamp)+json.dumps(frame).encode())
                            time.sleep(.04)
                        self.assertIs(calls[0],True)
                        self.assertIn((0,1,0),calls)
                        self.assertIs(calls[-1],False)
                        self.assertEqual(self.rc.disables,0)
                        self.assertEqual([int(r.split(b",")[3]) for r in frames],list(range(1,len(frames)+1)))
                    ui.send(packet(2))
                    worker.join(1)
                    self.assertFalse(worker.is_alive())
                    self.arm.finish("align")
                    self.assertEqual(self.rc.disables,1)
                    self.assertEqual(self.rc.aborts,0)
                    self.assertEqual(len(frames[-1].split(b',')),17)
                else:
                    self.assertTrue(replies[-1].startswith(b"FAULT"))
                    self.assertEqual(self.rc.aborts,1)
                    self.assertEqual(self.rc.moves,1)
            finally:
                done.set()
                worker.join(2)
                self.assertFalse(worker.is_alive())
        if case in ('ok','handoff'):
            self.assertFalse(errors,errors)

    def test_handoff(self): self.run_udp("handoff")
    def test_udp(self): self.run_udp("ok")
    def test_cancel(self): self.run_udp("cancel")
    def test_timeout(self): self.run_udp("timeout")


class TurnBrakeTests(unittest.TestCase):
    @staticmethod
    def yaw(deg):
        return Rotation.from_euler("z",deg,degrees=True)

    def test_deliberate_slow_turn_and_duplicate_sample(self):
        brake=z.TurnBrake()
        for i in range(80):
            # A repeated sample every other tick, including quaternion sign flips.
            angle=6*(i-i%2)*z.SERVO_PERIOD
            q=self.yaw(angle).as_quat()*(-1 if i%2 else 1)
            self.assertAlmostEqual(brake.update(Rotation.from_quat(q),i*.008),1.)

    def test_braking_is_bounded_and_a_gap_does_not_release_it(self):
        brake=z.TurnBrake()
        for i in range(35):
            q=self.yaw(.24*min(i,15))
            prev=brake.gain
            gain=brake.update(q,i*.008)
            self.assertLessEqual(abs(gain-prev),brake.SLEW+1e-10)
        self.assertAlmostEqual(gain,brake.MIN_GAIN)
        self.assertAlmostEqual(brake.update(q,34*.008+.065),gain)
        for i in range(1,26):
            brake.update(self.yaw(3.6-.2*i),34*.008+.065+i*.008)
        self.assertAlmostEqual(brake.gain,1.)

    def test_stopped_turn_does_not_resume_old_error(self):
        plan=z.TipOrientation([0.,0.,0.])
        for i in range(61):
            angle=min(i,30)*.85+max(i-30,0)*.03
            plan.advance(self.yaw(angle).as_quat(),i*.008)
        self.assertLess(plan.brake.gain,1.)
        stopped=plan.current
        for i in range(61,160):
            plan.advance(self.yaw(angle).as_quat(),i*.008)
            self.assertLessEqual((plan.current*stopped.inv()).magnitude(),z.TURN_PENDING+1e-9)
            if i==63:
                settled=plan.current
            if i>63:
                self.assertLess((plan.current*settled.inv()).magnitude(),1e-10)
        self.assertFalse(plan.rotating)
        self.assertEqual(plan.brake.gain,1.)
        plan.advance(self.yaw(angle+4.9).as_quat(),1.28)
        self.assertFalse(plan.rotating)
        plan.advance(self.yaw(angle+5.5).as_quat(),1.288)
        self.assertTrue(plan.rotating)
        self.assertGreater((plan.current*settled.inv()).magnitude(),0.)

    def test_turn_rate_and_wrap_during_reversal(self):
        plan=z.TipOrientation([0.,0.,math.radians(179)])
        for i,angle in enumerate([*range(32),*range(31,-26,-1)]):
            prev=plan.current
            z0=plan.rpy[2]
            plan.advance(self.yaw(angle).as_quat(),i*.008)
            self.assertLessEqual((plan.current*prev.inv()).magnitude(),z.TURN_STEP+1e-9)
            self.assertLessEqual(abs(plan.rpy[2]-z0),z.TURN_STEP+1e-9)
            self.assertLessEqual(math.radians(plan.pending_deg),z.TURN_PENDING+1e-9)
        self.assertLess(plan.rpy[2],math.radians(179))


class AnalysisTests(unittest.TestCase):
    def test_tone_rms_with_drift_and_uneven_reads(self):
        t=np.arange(0,4,.008)
        t[1::2]+=.001
        p=np.column_stack([.2*t+np.cos(2*np.pi*5.2*t),np.sin(2*np.pi*5.2*t),t*0])
        self.assertAlmostEqual(analyze_touch.tone_rms(t,p),1.)
        self.assertIsNone(analyze_touch.tone_rms(t[:50],p[:50]))
        gap=(t<1)|(t>1.2)
        self.assertIsNone(analyze_touch.tone_rms(t[gap],p[gap]))

    def test_capture_respects_buttons_and_missing_orientation(self):
        import io, tempfile
        from contextlib import redirect_stdout
        from pathlib import Path
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/"Guide_partial.csv"
            lines=["elapsed_s,phase,unity_frame,read_ms,pen,space,valid,raw_x_mm,raw_y_mm,raw_z_mm,raw_qx,raw_qy,raw_qz,raw_qw"]
            for i in range(400):
                lines.append(f"{i*.01:.4f},held,{i},0.1,{int(i!=100)},0,{int(i!=120)},1,0,0,0,0,0,{(-1)**i}")
            path.write_text("\n".join(lines),encoding="utf-8")
            with redirect_stdout(io.StringIO()) as out:
                analyze_touch.analyze(path)
            self.assertIn("无效 1",out.getvalue())
            self.assertIn("1 帧按键与提示不一致",out.getvalue())
            self.assertIn("279 帧",out.getvalue())
            self.assertIn("姿态 RMS 0.0000",out.getvalue())

    def test_fixed_oscillation_time_shift(self):
        import io
        from contextlib import redirect_stdout
        frame=np.arange(400)
        x=np.sin(frame*.008*2*np.pi*5.2)[:,None]*np.array([.2,.1,0])
        with redirect_stdout(io.StringIO()) as out:
            analysis.fixed_chain(frame,np.zeros_like(x),x,np.roll(x,3,axis=0))
        self.assertIn("+24 ms",out.getvalue())
        self.assertIn("EDG 0.1581",out.getvalue())

    def test_near_stop_uses_each_channels_own_reference(self):
        import io
        from contextlib import redirect_stdout
        frame=np.arange(151)
        # A final 0.6° turn fixes the near-stop start at frame 50.
        hand=np.where(frame<50, frame*(4.4/49), 5.)
        turn=Rotation.from_euler("z",hand,degrees=True).as_quat()
        cmd=np.zeros((len(frame),6))
        cmd[:,5]=np.radians(np.minimum(frame,50)*.05)
        pose=cmd.copy()
        pose[:,5]=np.radians(50+np.minimum(frame,65)*.05)
        with redirect_stdout(io.StringIO()) as out:
            analysis.rotation_pauses(frame,turn,cmd,pose,np.ones(len(frame)))
        self.assertIn("姿态近停 1 段",out.getvalue())
        self.assertIn("指令 0.000°，EDG 回报 0.750°",out.getvalue())
        self.assertIn("起点倍率 1.00",out.getvalue())

    def test_lag_channels_and_quaternion_sign(self):
        frame = np.arange(180)
        x = np.column_stack([np.sin(frame*.073), np.cos(frame*.11), frame*.003])
        q = Rotation.from_rotvec(x).as_quat()
        previous = np.maximum(0, frame-4)
        self.assertEqual(analysis.best_lag(frame, x, x[previous])[0], 32)
        self.assertEqual(analysis.best_lag(frame, q, -q[previous], angular=True,
                                           sampled=True, limit=15)[0], 32)
        self.assertIsNone(analysis.best_lag(frame, x, x[previous], limit=4))
        self.assertIsNone(analysis.best_lag(frame, 0*x, 0*x))

    def test_no_interpolation_across_missing_response(self):
        frame = np.arange(100)
        x = np.array([frame >= 10], float).T
        y = np.array([frame >= 13], float).T
        self.assertEqual(analysis.first_response(frame, x, y), 24)
        keep = frame != 11
        self.assertIsNone(analysis.first_response(frame[keep], x[keep], y[keep]))
        self.assertIsNone(analysis.best_lag(frame[::2], x[::2], y[::2], sampled=True, limit=4))

    def test_fixed_pose_after_settling_only(self):
        frame = np.arange(60)
        cmd = np.zeros((60, 6))
        cmd[2:, 0] = 1
        pose = np.zeros_like(cmd)
        pose[:, 0] = 3600*(frame*.008)**3/6
        pose[:, 1] = -pose[:, 0]/2
        values = analysis.held_jerk(frame, cmd, pose)
        self.assertEqual(values.shape, (5, 3))
        self.assertEqual(analysis.matching_count(values, 3600), 10)
        self.assertEqual(analysis.matching_count(values, 4000), 0)
        keep = frame != 55
        self.assertEqual(len(analysis.held_jerk(frame[keep], cmd[keep], pose[keep])), 1)
        cmd[50:, 3] = .001
        self.assertEqual(analysis.held_jerk(frame, cmd, pose).size, 0)

    def test_peak_uses_edg_time_and_rejects_short_windows(self):
        k = np.arange(640)
        k = k[k % 20 != 1]
        x = np.sin(2*np.pi*5.2*k*.008)[:, None]
        self.assertAlmostEqual(analysis.hold_peak(k, x)[0], 5.2, places=1)
        self.assertIsNone(analysis.hold_peak(k[:120], x[:120]))
        self.assertIsNone(analysis.hold_peak(k, 0*x))


class NlfAbTests(unittest.TestCase):
    def test_shared_reference_and_derivative_bounds(self):
        p=z.nlf_trial
        samples=np.array([row[1:] for row in p.POINTS])
        self.assertEqual(samples.shape,(p.N,3))
        self.assertTrue(np.all(np.count_nonzero(samples,axis=1)<=1))
        np.testing.assert_array_equal(np.abs(samples).max(axis=0),p.EXTENTS)
        for order,limit in enumerate([[p.LINEAR_RATE,p.LINEAR_RATE,p.PITCH_RATE],[600,600,150],[3600,3600,1500]],1):
            self.assertTrue((np.abs(np.diff(samples,n=order,axis=0)/.008**order).max(axis=0)<=np.array(limit)+1e-5).all())
        self.assertTrue(np.all(samples[:p.BASELINE]==0) and np.all(samples[-p.HOLD:]==0))
        for (_,target),(_,_,start,end,_) in zip(p.STOPS,p.LEGS,strict=True):
            self.assertEqual(end-start,p.HOLD)
            self.assertTrue(np.all(samples[start:end]==target))
        with self.assertRaises(ValueError):
            p.targets((0.,0.,0.,0.,math.radians(85-p.EXTENTS[2]+.1),0.))

    q0=[87.284,55.072,-91.768,128.037,-269.579,215.053]
    tcp0=[-88.8708378,570.2975281,129.6467670,3.1266063,-.019476,2.482646]

    def test_preflight_and_branch(self):
        import nlf_kinematics as kin
        p=z.nlf_trial
        predicted=kin.predict(self.q0,self.tcp0,z.LIMITS,p.JOINT_RATE)
        np.testing.assert_allclose(predicted[-1],self.q0,atol=1e-6)
        pos,rot=analysis.model_flange(predicted)
        expected=np.asarray(p.targets([*pos[0],*rot[0].as_euler("xyz")]))
        self.assertLess(np.max(np.linalg.norm(pos-expected[:,:3],axis=1)),.1)
        self.assertLess(np.degrees((rot*Rotation.from_euler("xyz",expected[:,3:]).inv()).magnitude()).max(),.05)
        with self.assertRaisesRegex(ValueError,"不符"):
            kin.predict(self.q0,[0]+self.tcp0[1:],z.LIMITS,p.JOINT_RATE)
        with self.assertRaisesRegex(ValueError,"速度"):
            kin.predict(self.q0,self.tcp0,z.LIMITS,.01)

    def test_tracking_checks_one_recent_pose_and_joints_together(self):
        from collections import deque
        p0=[0.]*6
        p1=[12.,0.,0.,0.,0.,0.]
        q1=[7.,0.,0.,0.,0.,0.]
        history=deque([(0.,p0,p0),(.2,p1,q1)])
        s=z.Sample(.208,0,p0,p0,None,False)
        self.assertEqual(z.trial_tracking(s,history),0.)
        s.q=q1
        with self.assertRaisesRegex(RuntimeError,"偏离"):
            z.trial_tracking(s,history)
        s.q=p0
        s.start=.241
        with self.assertRaisesRegex(RuntimeError,"偏离"):
            z.trial_tracking(s,history)
        s.q=q1
        s.tcp=p1[:3]+[0.,.04,0.]
        with self.assertRaisesRegex(RuntimeError,"偏离"):
            z.trial_tracking(s,history)

    def ab_session(self):
        from unittest.mock import Mock, patch
        from itertools import count
        # Strictly increasing test clock for separate press and liveness datagrams.
        stamp=patch.object(z,"ticks",side_effect=count(10**10,1000))
        stamp.start()
        self.addCleanup(stamp.stop)
        addr=("127.0.0.1",10000)
        sock=Mock()
        sock.recvfrom.side_effect=BlockingIOError
        b=z.Bridge(sock,42)
        b.client=addr
        b.sent=z.ticks()-100000
        b.last=z.clock()
        return b,addr,b"ZYP3"+z.nlf_trial.DIGEST.encode()

    def test_f5_requires_ordered_explicit_permission(self):
        b,addr,token=self.ab_session()
        self.assertIsNone(b.trial)
        with self.assertRaises(RuntimeError):
            b.receive(packet(5)+token,addr)
        b.status="HOLD"
        with self.assertRaises(RuntimeError):
            b.receive(packet(7),addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(5)+token,addr)
        self.assertIn(z.nlf_trial.DIGEST,b.receive(packet(7)+b"ZYP3",addr))
        with self.assertRaises(RuntimeError):
            b.receive(packet(5)+b"ZYP2"+token[4:],addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(8)+b"ZYP3A",addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(6)+token,addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(5)+b"junk",addr)
        b.receive(packet(1),addr)
        self.assertIsNone(b.trial)
        self.assertEqual(b.receive(packet(5)+token,addr),"AB A PREP")
        stamp=b.sent
        b.receive(packet(1),addr)
        self.assertEqual(b.sent,stamp)
        for _ in range(3):
            self.assertEqual(b.receive(packet(8)+b"ZYP3A",addr),"AB A PREP")
        self.assertGreater(b.sent,stamp)
        with self.assertRaises(RuntimeError):
            b.receive(packet(5)+token,addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(6)+token,addr)
        b.receive(packet(2),addr)
        self.assertEqual(b.failure,"cancelled")

    def test_wait_b_requires_new_edge_no_auto_restart(self):
        b,addr,token=self.ab_session()
        b.status="HOLD"
        b.receive(packet(7)+b"ZYP3",addr)
        b.receive(packet(5)+token,addr)
        early=packet(6)+token
        b.wait_for_b(lambda:True)
        self.assertEqual(b.status,"AB WAIT_B")
        self.assertEqual(b.receive(packet(8)+b"ZYP3A",addr),"AB WAIT_B")
        with self.assertRaises(RuntimeError):
            b.receive(early,addr)
        with self.assertRaises(RuntimeError):
            b.receive(packet(8)+b"ZYP3B",addr)
        b.receive(packet(1),addr)
        self.assertIsNone(b.trial)
        self.assertEqual(b.receive(packet(6)+token,addr),"AB B PREP")
        self.assertEqual(b.receive(packet(8)+b"ZYP3B",addr),"AB B PREP")
        self.assertEqual(b.trial,"B")

    def test_shutdown_during_a_never_advertises_b(self):
        b,addr,token=self.ab_session()
        b.status="HOLD"
        b.receive(packet(7)+b"ZYP3",addr)
        b.receive(packet(5)+token,addr)
        with self.assertRaisesRegex(RuntimeError,"Unity disconnected"):
            b.wait_for_b(lambda:False)
        b.last=z.clock()-z.LEASE-1
        with self.assertRaisesRegex(RuntimeError,"心跳"):
            b.wait_for_b(lambda:True)
        b.sock.recvfrom.side_effect=[(packet(2),addr)]
        with self.assertRaisesRegex(RuntimeError,"cancelled"):
            b.wait_for_b(lambda:True)
        b.sock.sendto.assert_not_called()

    def test_only_offered_reference_and_fresh_edge_can_start_a_new_b(self):
        from types import SimpleNamespace
        b,addr,token=self.ab_session()
        ref=SimpleNamespace(name="20261230_172945_align_40204.csv",sha="d"*64,tcp=tuple(self.tcp0),q=tuple(self.q0))
        s=z.Sample(0,0,self.q0,self.tcp0,None,True)
        self.assertTrue(z.matching_start(ref,s,(0,0)))
        self.assertFalse(z.matching_start(ref,s,(1,0)))
        s.tcp=[self.tcp0[0]+.31,*self.tcp0[1:]]
        self.assertFalse(z.matching_start(ref,s,(0,0)))
        s.tcp=self.tcp0
        s.q=[self.q0[0]+360,*self.q0[1:]]
        self.assertFalse(z.matching_start(ref,s,(0,0)))
        b.status="HOLD"
        b.reference=ref
        edge=token+ref.sha.encode()
        early=packet(9)+edge
        with self.assertRaises(RuntimeError):
            b.receive(early,addr)
        profile=b.receive(packet(7)+b"ZYP3R",addr)
        self.assertEqual(profile.split()[0:4],["AB_PROFILE4",z.nlf_trial.DIGEST,ref.sha,"20261230_172945"])
        for invalid in (early,packet(6)+token,packet(9)+token+b"0"*64,packet(8)+b"ZYP3B"):
            with self.assertRaises(RuntimeError):
                b.receive(invalid,addr)
            self.assertIsNone(b.trial)
        self.assertEqual(b.receive(packet(9)+edge,addr),"AB B PREP")
        self.assertTrue(b.reuse_a)
        self.assertEqual(b.trial_anchor,ref.tcp)
        with self.assertRaises(RuntimeError):
            b.receive(packet(9)+edge,addr)

    def test_live_link_has_one_second_boundary(self):
        from unittest.mock import patch
        self.assertEqual(z.LEASE,1.)
        b,_,_=self.ab_session()
        b.last=0.
        for age in (.250,.265,.999,1.):
            with patch.object(z,"clock",return_value=age):
                if age<1.:
                    b.permit()
                else:
                    with self.assertRaisesRegex(RuntimeError,"heartbeat timeout"):
                        b.permit()

    def test_filter_setup_distinguishes_queued_heartbeat_from_gap(self):
        from unittest.mock import patch
        b,addr,token=self.ab_session()
        b.status="HOLD"
        b.receive(packet(7)+b"ZYP3",addr)
        b.receive(packet(5)+token,addr)
        b.configuring_trial=True
        origin=b.sent
        b.last=z.clock()-1.025
        old=b.last
        def beat(ms):
            return z.HEADER.pack(z.MAGIC,42,8,origin+ms*10000)+b"ZYP3A"
        with patch.object(z,"ticks",return_value=origin+10250000):
            self.assertIsNone(b.receive(beat(10),addr))
            self.assertEqual(b.last,old)
            with self.assertRaisesRegex(RuntimeError,"heartbeat timeout"):
                b.permit()
            b.sock.recvfrom.side_effect=[*((beat(i),addr) for i in range(30,1025,20)),BlockingIOError]
            b.permit()
            self.assertLess(z.clock()-b.last,.05)
        with patch.object(z,"ticks",return_value=origin+20100000):
            with self.assertRaisesRegex(RuntimeError,"实验心跳中断"):
                b.receive(beat(2010),addr)
        b.receive(packet(2),addr)
        with self.assertRaisesRegex(RuntimeError,"cancelled"):
            b.permit()

    def test_after_filter_requires_new_controller_time_and_keeps_live_lease(self):
        from types import SimpleNamespace
        from unittest.mock import Mock,patch
        rc=Mock()
        rc.edg_get_stat.return_value=(0,[np.deg2rad(self.q0).tolist(),[0.]*6,[],self.tcp0])
        arm=SimpleNamespace(rc=rc,pending=False)
        # 17:21 B: frame 219 at the last poll, 252 in the post-RPC cache.
        first=(1798622433,5632794,219)
        cached=(1798622433,269618687,252)
        new=(1798622433,277618687,253)
        now=[.265]
        with patch.object(z,"local_ip",return_value="127.0.0.1"),patch.object(
                z,"clock",lambda:now[0]),patch.object(z.time,"sleep",lambda t:now.__setitem__(0,now[0]+t)):
            feed=z.EdgFeedback(arm,0)
            feed.active=True
            feed.last_id=first
            rc.edg_stat_details.return_value=(0,cached)
            self.assertTrue(feed.current().idle)
            feed.received=0.
            now[0]=.999
            self.assertIsNone(feed.current())
            now[0]=1.
            with self.assertRaisesRegex(RuntimeError,"断流"):
                feed.current()
            rc.edg_stat_details.side_effect=[(0,cached),(0,cached),(0,new),(0,new)]
            s=feed.after_filter(lambda:None)
            self.assertTrue(s.idle)
            self.assertEqual(feed.last_id,new)
            rc.edg_stat_details.side_effect=None
            rc.edg_stat_details.return_value=(0,new)
            stamp=feed.received
            with self.assertRaisesRegex(RuntimeError,"未收到新 EDG"):
                feed.after_filter(lambda:None)
            self.assertEqual(feed.received,stamp)
            with self.assertRaisesRegex(RuntimeError,"断流"):
                feed.current()
            rc.edg_stat_details.return_value=(0,cached)
            with self.assertRaisesRegex(RuntimeError,"回退"):
                feed.after_filter(lambda:None)
            arm.pending=True
            with self.assertRaisesRegex(RuntimeError,"运动中"):
                feed.after_filter(lambda:None)

    def test_csv_worker_preserves_order_without_blocking_control(self):
        from types import SimpleNamespace
        started,release=threading.Event(),threading.Event()
        written=[]
        def write(row):
            if row==[1]:
                started.set()
                if not release.wait(2):
                    raise RuntimeError("writer blocked the caller")
            written.append(row)
        with z.SessionTrace(SimpleNamespace(writerow=write)) as trace:
            trace.writerow([0])
            self.assertEqual(written,[[0]])
            trace.background()
            trace.writerow([1])
            try:
                self.assertTrue(started.wait(1))
                trace.background()
                trace.writerow([2])
                self.assertEqual(written,[[0]])
            finally:
                release.set()
        self.assertEqual(written,[[0],[1],[2]])

    def test_csv_worker_failure_surfaces_after_cleanup(self):
        from types import SimpleNamespace
        def fail(row):
            raise OSError("disk full")
        with self.assertRaisesRegex(RuntimeError,"disk full"):
            with z.SessionTrace(SimpleNamespace(writerow=fail)) as trace:
                trace.background()
                trace.writerow([0])
                trace.worker.join(1)
                with self.assertRaisesRegex(RuntimeError,"disk full"):
                    trace.check()
                trace.writerow(["motion_abort"])
                trace.writerow(["disable_robot"])

    def exercise(self,group,stop=None,fail_filter=False,servo=1,frozen=False,cancel_prep=False,
                 sync_error=False,stall=None,reuse=False):
        from unittest.mock import patch
        from types import SimpleNamespace
        import nlf_kinematics as kin
        pose=self.tcp0
        q=self.q0
        predicted=kin.predict(q,pose,z.LIMITS,z.nlf_trial.JOINT_RATE)
        rows,calls,cmds=[],[],[]
        anchor=tuple(pose) if group=="B" else None
        bridge=SimpleNamespace(trial=group,last=0.,path=[q,q],session=42,trial_anchor=anchor,
                               set_status=lambda msg:None)
        if reuse:
            bridge.reuse_a=True
            bridge.reference=SimpleNamespace(name="20261230_172945_align_40204.csv",
                                              sha="a"*64,tcp=anchor,q=tuple(q))
        elapsed=[0.]
        def sample():
            moved=bool(cmds) and not frozen
            joints=predicted[len(cmds)-1].tolist() if moved else q
            return z.Sample(elapsed[0],42,joints,cmds[-1] if moved else pose,(0,1,1),True,[0.]*6)
        def permit():
            bridge.last=elapsed[0]
            if (stop is not None and len(cmds)>=stop) or (cancel_prep and elapsed[0]>.5):
                raise RuntimeError("cancelled")
        bridge.permit=permit
        def send(name,*args):
            if name=="edg_servo_p":
                self.assertEqual(args[1:],(0,1,0))
                cmds.append(args[0])
                if stall=="sdk" and len(cmds)==85:
                    elapsed[0]+=.0825
            else:
                calls.append((name,*args))
            if name=="get_actual_tcp_position":
                self.assertGreaterEqual(elapsed[0],1.5)
                self.assertFalse(cmds)
                return pose
            if name=="servo_move_enable" and args[0]:
                self.assertFalse(bridge.configuring_trial)
                self.assertEqual(rows[-1][1],"ab_filter_sync")
            if name=="is_in_servomove":
                self.assertIn(len(cmds),(84,z.nlf_trial.BASELINE//2))
                self.assertTrue(all(cmd==pose for cmd in cmds))
                return servo
            if fail_filter and name=="servo_move_use_none_filter":
                raise RuntimeError("filter error")
            if name=="servo_move_use_none_filter":
                elapsed[0]+=.238244
        arm=SimpleNamespace(snapshot=sample,call=send,frame_ids=(0,0),trace=SimpleNamespace(writerow=rows.append),
                            stop=lambda:calls.append(("abort",)))
        def read():
            i=round(elapsed[0]*125)
            feed.last_id=(i//125,(i%125)*8000000,i%256)
            s=sample()
            if stall=="read" and len(cmds)==84:
                elapsed[0]+=.0825
            return s
        def sleep(sec):
            delayed=(stall=="sleep" and len(cmds)==84) or (stall=="move" and len(cmds)==270)
            elapsed[0]+=.0825 if delayed else sec
        def sync(permit):
            self.assertTrue(bridge.configuring_trial)
            self.assertFalse(cmds)
            permit()
            if sync_error:
                raise RuntimeError("未收到新 EDG")
            elapsed[0]+=.008
            return read()
        with patch.object(z,"EdgFeedback") as cls,patch.object(z,"clock",lambda:elapsed[0]),patch.object(
                z.time,"sleep",sleep),patch.object(z,"report"):
            feed=cls.return_value
            feed.current.side_effect=read
            feed.after_filter.side_effect=sync
            def run():
                z.run_nlf_trial(bridge,arm,group,lambda pkt:None,0,lambda:True)
            if stop is not None or fail_filter or servo!=1 or frozen or cancel_prep or sync_error or stall:
                reason=("发令超时" if stall=="sdk" else "第 271 点未发" if stall=="move" else
                        "第 85 点未发" if stall=="read" and servo else
                        "反馈偏离轨迹" if frozen else "未处于伺服模式" if servo!=1
                        else "filter error" if fail_filter else "未收到新 EDG" if sync_error else "cancelled")
                with self.assertRaisesRegex(RuntimeError,reason):
                    run()
                self.assertFalse(any(r[1]=="ab_complete" for r in rows))
            else:
                run()
                self.assertEqual(rows[-1][1],"ab_complete")
                self.assertEqual(len(cmds),z.nlf_trial.N)
            feed.close.assert_called_once()
        return calls,cmds,rows

    def test_cross_session_b_starts_at_first_point(self):
        calls,cmds,rows=self.exercise("B",reuse=True)
        self.assertEqual(rows[0][1],"ab_reference")
        self.assertEqual(rows[0][3:6],["B","20261230_172945_align_40204.csv","a"*64])
        self.assertEqual(next(r for r in rows if r[1]=="ab_point")[3:6],["B",0,"baseline"])
        self.assertEqual(cmds,[list(c) for c in z.nlf_trial.targets(self.tcp0)])
        self.assertEqual(calls[-1],("servo_move_use_carte_NLF",*z.SERVO_NLF))

    def test_baseline_timing_fault_retains_stage_and_does_not_replay(self):
        import io
        from contextlib import redirect_stdout
        calls,cmds,rows=self.exercise("B",stall="sleep",stop=270)
        self.assertEqual(len(cmds),270)
        self.assertEqual(next(r[4] for r in rows if r[1]=="ab_hold_check"),84)
        self.assertEqual(sum(c[0]=="servo_move_enable" and c[1] for c in calls),1)
        _,cmds,_=self.exercise("B",stall="sleep",servo=0)
        self.assertEqual(len(cmds),84)
        _,cmds,rows=self.exercise("B",stall="move")
        self.assertEqual(len(cmds),270)
        self.assertEqual(rows[-1][6],"unsent")
        for stall,column in (("read",16),("sdk",8)):
            with self.subTest(stall=stall):
                calls,cmds,rows=self.exercise("B",stall=stall)
                self.assertEqual(len(cmds),85 if stall=="sdk" else 84)
                self.assertTrue(all(c==self.tcp0 for c in cmds))
                self.assertEqual(calls[-3:],[("abort",),("servo_move_enable",False,True),
                                             ("servo_move_use_carte_NLF",*z.SERVO_NLF)])
                fault=rows[-1]
                self.assertEqual(fault[1],"ab_timing")
                self.assertEqual(fault[3:7],["B",84,"baseline","sdk_timeout" if stall=="sdk" else "unsent"])
                self.assertAlmostEqual(fault[column],82.5)
                self.assertAlmostEqual(sum(fault[10:20]),fault[2],places=3)
                self.assertEqual(fault[7],82.5 if stall=="read" else 0.)
                with redirect_stdout(io.StringIO()) as out:
                    analysis.ab_report([list(map(str,fault))])
                self.assertIn("第 85 点",out.getvalue())

    def test_same_commands_restore_filter(self):
        a,first,one=self.exercise("A")
        b,second,two=self.exercise("B")
        self.assertEqual(first,second)
        self.assertEqual(a[0],b[0])
        self.assertEqual(a[0],("get_actual_tcp_position",))
        self.assertEqual(a[1],("servo_move_use_carte_NLF",*z.SERVO_NLF))
        self.assertEqual(b[1],("servo_move_use_none_filter",))
        self.assertEqual(a[2:],b[2:-1])
        self.assertEqual(b[-1],a[1])
        self.assertEqual(next(r[2] for r in two if r[1]=="ab_filter_sync"),238.244)
        self.assertEqual(one[0][4],two[0][4])
        # Log parser must not mistake a successful SDK return with frozen feedback for improvement.
        import io
        from contextlib import redirect_stdout
        nlf=[0,"servo_move_use_carte_NLF",0,0,*z.SERVO_NLF]
        off=[0,"servo_move_use_none_filter",0,0]
        with redirect_stdout(io.StringIO()) as output:
            analysis.ab_report([list(map(str,row)) for row in [nlf,*one,off,nlf]])
        self.assertIn("A 单组",output.getvalue())
        self.assertIn("不作因果判断",output.getvalue())
        self.assertNotIn("已核对相对轨迹",output.getvalue())
        events=[nlf]+one+[off]+two[:-1]+[nlf,two[-1]]
        frozen=[list(map(str,row)) for row in events]
        for row in frozen:
            if row[1]=="ab_point":
                row[15:21]=list(map(str,self.tcp0))
        with redirect_stdout(io.StringIO()) as output:
            analysis.ab_report(frozen)
        self.assertIn("未观察到足够",output.getvalue())
        with redirect_stdout(io.StringIO()) as output:
            analysis.ab_report([list(map(str,row)) for row in events])
        self.assertIn("已核对相对轨迹",output.getvalue())
        self.assertIn("P0",output.getvalue())
        next(row for row in one if row[1]=="ab_point")[9]+=1
        with redirect_stdout(io.StringIO()) as output:
            analysis.ab_report([list(map(str,row)) for row in events])
        self.assertIn("未匹配标准轨迹",output.getvalue())

    def test_abort_in_prep_or_missing_servo_never_sends_motion(self):
        calls,cmds,_=self.exercise("A",cancel_prep=True)
        self.assertFalse(calls or cmds)
        calls,cmds,rows=self.exercise("B",servo=0)
        self.assertEqual(len(cmds),z.nlf_trial.BASELINE//2)
        self.assertTrue(all(c==self.tcp0 for c in cmds))
        self.assertEqual(rows[-1][1],"ab_servo")
        self.assertEqual(rows[-1][-1],0)
        self.assertEqual(calls[-3:],[("abort",),("servo_move_enable",False,True),("servo_move_use_carte_NLF",*z.SERVO_NLF)])

    def test_tracking_fault_keeps_unsent_sample(self):
        calls,cmds,rows=self.exercise("A",frozen=True)
        self.assertEqual(calls[-2:],[("abort",),("servo_move_enable",False,True)])
        fault=rows[-1]
        self.assertEqual(fault[1],"ab_fault")
        self.assertEqual(fault[3:6],["A",len(cmds),"move_Z+"])
        self.assertEqual(fault[9:15],cmds[-1])
        self.assertEqual(fault[15:21],self.tcp0)
        self.assertLessEqual(fault[2],240)
        self.assertGreater(fault[33],4)
        self.assertLess(fault[33],5)
        self.assertAlmostEqual(fault[34],0.)
        self.assertLess(fault[35],5)
        self.assertEqual(fault[37:43],cmds[fault[36]])
        self.assertAlmostEqual(math.dist(fault[37:40],self.tcp0[:3]),fault[33])
        from contextlib import redirect_stdout
        import io
        events=[[0,"servo_move_use_carte_NLF",0,0,*z.SERVO_NLF],*rows]
        with redirect_stdout(io.StringIO()) as output:
            analysis.ab_report([list(map(str,row)) for row in events])
        for expected in ("is_in_servomove=1",f"已发 {len(cmds)} 点","最匹配已发目标","不作因果判断"):
            self.assertIn(expected,output.getvalue())

    def test_abort_without_replay_and_failed_selection(self):
        calls,cmds,_=self.exercise("B",sync_error=True)
        self.assertFalse(cmds)
        self.assertFalse(any(c[0]=="servo_move_enable" for c in calls))
        self.assertEqual(calls[-1],("servo_move_use_carte_NLF",*z.SERVO_NLF))
        a,cmds,_=self.exercise("B",stop=270)
        self.assertEqual(len(cmds),270)
        self.assertEqual(a[-3:],[("abort",),("servo_move_enable",False,True),("servo_move_use_carte_NLF",*z.SERVO_NLF)])
        calls,cmds,_=self.exercise("B",fail_filter=True)
        self.assertFalse(cmds)
        self.assertFalse(any(c[0]=="servo_move_enable" for c in calls))


if __name__=="__main__":
    unittest.main(verbosity=2)
