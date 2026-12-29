# -*- coding: utf-8 -*-
"""jakapak —— JAKA 机械臂轻量 Python 封装."""
from .jaka_arm import JakaArm
from . import config

__all__ = ["JakaArm", "config"]
__version__ = "0.1.0"