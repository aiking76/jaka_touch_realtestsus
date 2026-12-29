# -*- coding: utf-8 -*-
"""JAKA 机械臂封装独立配置. 所有需要现场调整的参数集中在这里."""

# 控制器
ROBOT_IP = "192.168.10.63"   # 机械臂控制器 IP
PAYLOAD_KG = 0.5             # 负载 (kg), connect() 时下发 set_payload
RAPID_RATE = 1.0             # 全局倍率, connect() 时下发 set_rapidrate

# 默认运动速度 (mm/s)
SPEED_APPROACH = 20.0        # move_linear 的默认速度