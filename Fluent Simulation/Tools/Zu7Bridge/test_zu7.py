"""Hardware-free regression tests. All network tests bind only random loopback ports."""
import json
import math
import socket
import struct
import threading
import time
import unittest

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
            durations["get_robot_state"]=200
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
        old.start-=.318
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
                self.assertLess(now-frames[-1],250)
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
        with patch.object(z,"ticks",return_value=base+10**7), patch.object(z,"clock",return_value=1.0):
            for times, expected in ((range(40,1001,40),None),
                                    (range(40,681,40),"heartbeat timeout"),
                                    ([40,80,120,400,440,960],"heartbeat gap")):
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
                    self.assertEqual(bridge.last,1.0)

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
            time.sleep(.792)
            return read()
        self.rc.get_joint_position=delayed
        with self.assertRaisesRegex(RuntimeError,"stale"):
            z.demo(self.arm,.5)
        self.assertEqual(self.rc.moves,0)

    def test_slow_move_aborts(self):
        issue=self.rc.joint_move_extend
        def delayed(*args):
            result=issue(*args)
            time.sleep(.792)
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
            ui.settimeout(1)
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


if __name__=="__main__":
    unittest.main(verbosity=2)
