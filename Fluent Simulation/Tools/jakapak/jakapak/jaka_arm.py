# -*- coding: utf-8 -*-
"""JAKA 机械臂薄封装: 连接 / 移动 / 读位姿.

API 与原始工程 detect-cut-jaka/robot/jaka_arm.py 保持一致, 仅去掉对外部项目的依赖.
所有位姿/关节按 JAKA 约定: 位置 mm, 姿态/关节 rad, RPY 顺序为 ZYX (Rz @ Ry @ Rx).
"""
import time
import math
import numpy as np

from . import config as CFG

_jkrc = None


def _load_jkrc():
    """延迟导入 JAKA 官方 SDK (jkrc). 未安装时给出明确提示, dry_run 模式不需要它."""
    global _jkrc
    if _jkrc is None:
        try:
            import jkrc
        except ImportError as e:
            raise ImportError(
                "未检测到 jkrc (JAKA 官方 SDK). 请先安装 JAKA SDK 的 Python 绑定 "
                "(jkrc.pyd), 或使用 dry_run=True 进行离线测试."
            ) from e
        _jkrc = jkrc
    return _jkrc


class JakaArm:
    def __init__(self, ip=CFG.ROBOT_IP, dry_run=False,
                 payload_kg=CFG.PAYLOAD_KG, rapid_rate=CFG.RAPID_RATE):
        self.ip = ip
        self.dry_run = dry_run
        self.payload_kg = payload_kg
        self.rapid_rate = rapid_rate
        self.rc = None

    def connect(self):
        if self.dry_run:
            print("[dry-run] 不连机器人")
            return
        jkrc = _load_jkrc()
        print("连接控制器 %s ..." % self.ip)
        self.rc = jkrc.RC(self.ip)
        self._chk(self.rc.login(), "login")
        self._chk(self.rc.power_on(), "power_on")
        self._chk(self.rc.enable_robot(), "enable_robot")
        try:
            self.rc.set_rapidrate(self.rapid_rate)
        except Exception as e:
            print("set_rapidrate 跳过:", e)
        try:
            self.rc.set_payload(self.payload_kg, [0, 0, 0])
        except Exception as e:
            print("set_payload 跳过:", e)

    def enable(self):
        """重新使能机器人（拖拽模式结束后调用，确保能收运动指令）。"""
        if self.dry_run:
            print("  [dry] enable_robot")
            return
        self._chk(self.rc.enable_robot(), "enable_robot")

    def _wait_in_pos(self, timeout=60.0):
        """等待到位；超时返回 False（避免无限卡死）。"""
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < timeout:
            try:
                code, data = self.rc.is_in_pos()
                if code == 0 and data:
                    return True
            except Exception:
                return True
            time.sleep(0.02)
        return False

    def _chk(self, ret, name):
        code = ret[0] if isinstance(ret, (tuple, list)) else ret
        if code != 0:
            raise RuntimeError("%s 失败: 返回 %s" % (name, ret))

    def get_tcp(self):
        if self.dry_run:
            return [0.0] * 6
        code, data = self.rc.get_tcp_position()
        if code != 0:
            raise RuntimeError("get_tcp_position 失败: %s" % code)
        return [float(v) for v in data]

    def get_joints(self):
        if self.dry_run:
            return [0.0] * 6
        code, data = self.rc.get_joint_position()
        if code != 0:
            raise RuntimeError("get_joint_position 失败: %s" % code)
        return [float(v) for v in data]

    def move_linear(self, pose6, speed=CFG.SPEED_APPROACH, block=True):
        if self.dry_run:
            print("  [dry] MoveL -> [%.1f %.1f %.1f] rpy(%.1f %.1f %.1f) v=%.1f"
                  % (pose6[0], pose6[1], pose6[2],
                     math.degrees(pose6[3]), math.degrees(pose6[4]), math.degrees(pose6[5]),
                     speed))
            return
        self.rc.linear_move([float(v) for v in pose6], 0, bool(block), float(speed))
        if block and not self._wait_in_pos():
            self.motion_abort()
            raise RuntimeError("move_linear 到位超时 (%.0fs): 目标 %s，检查拖拽/使能/可达性"
                               % (60.0, [round(v, 2) for v in pose6]))

    def move_joint(self, joint6, speed=0.2):
        if self.dry_run:
            print("  [dry] JointM ->", [round(math.degrees(j), 1) for j in joint6])
            return
        self.rc.joint_move([float(v) for v in joint6], 0, True, float(speed))

    # ===== 笛卡尔伺服 (servo_p 流式下发) =====
    def servo_enable(self, on):
        """开启/关闭伺服模式。开启后只认 servo_p 下发，普通 move 会失效。"""
        if self.dry_run:
            print("  [dry] servo_enable", on)
            return
        self._chk(self.rc.servo_move_enable(bool(on), True), "servo_move_enable")

    def servo_p(self, pose6, step_num=1):
        """下发一个笛卡尔伺服目标点 (8ms 周期流式)。"""
        if self.dry_run:
            print("  [dry] servo_p -> [%.1f %.1f %.1f] rpy(%.1f %.1f %.1f)"
                  % (pose6[0], pose6[1], pose6[2],
                     math.degrees(pose6[3]), math.degrees(pose6[4]), math.degrees(pose6[5])))
            return
        self._chk(self.rc.servo_p([float(v) for v in pose6], 0, int(step_num), [0, 0, 1]),
                  "servo_p")

    def motion_abort(self):
        if self.dry_run or self.rc is None:
            return
        try:
            self.rc.motion_abort()
        except Exception:
            pass

    def drag_mode(self, on):
        if self.dry_run:
            print("  [dry] drag_mode", on)
            return
        self.rc.drag_mode_enable(bool(on))

    def disconnect(self):
        if self.dry_run or self.rc is None:
            return
        try:
            self.servo_enable(False)
        except Exception:
            pass
        try:
            self.rc.disable_robot()
            self.rc.power_off()
            self.rc.logout()
        except Exception:
            pass