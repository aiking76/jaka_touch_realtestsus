# jakapak

JAKA Zu 系列协作机械臂的轻量 Python 封装（基于 JAKA 官方 `jkrc` SDK），从 `detect-cut-jaka/robot/jaka_arm.py` 中独立抽离而来。

- 一个类 `JakaArm`，覆盖连接、使能、读取 TCP / 关节、直线运动、关节运动、笛卡尔伺服（servo-p）、拖拽模式、急停等常用操作
- 不依赖任何具体业务工程（相机 / 手眼标定 / 视觉 / 切割规划全部剥离）
- 支持 `dry_run=True` 离线演练：不连机械臂、不需要 `jkrc` 也能跑通全部接口
- 参数集中在 `jakapak/config.py`，简洁易改

## 目录结构

```text
jakapak/
├── README.md                 # 本文件
├── pyproject.toml            # 可 pip 安装的包配置
├── requirements.txt          # 运行依赖
├── .gitignore
├── jakapak/
│   ├── __init__.py           # 导出 JakaArm / config
│   ├── jaka_arm.py           # JakaArm 封装类（核心）
│   └── config.py             # 独立配置：IP、负载、倍率、默认速度
└── examples/
    ├── demo_dry_run.py       # 离线 dry-run 演示（无需 jkrc，可直接跑）
    ├── demo_connect.py       # 连接真机示例（默认 dry_run，加 --real 才连）
    └── demo_move_servo.py    # 直线运动 + 伺服模式示例（默认 dry_run）
```

## 环境要求

- Windows（`jkrc` 是 JAKA 官方 Windows 二进制 SDK `jkrc.pyd`）
- Python 3.8+
- `numpy`
- 真机控制需要 JAKA 官方 SDK 的 Python 绑定 `jkrc`：
  - `jkrc.pyd` 是厂商二进制，**不在 PyPI 上，也不随本仓库提交**
  - 请从 JAKA 官方 SDK 包中获取 `jkrc.pyd`，放到当前 Python 环境的 `Lib\site-packages\` 下
  - 未安装 `jkrc` 时，`import jakapak` 以及 `dry_run=True` 仍可正常使用；真机 `connect()` 时会给出明确的 `ImportError`

安装依赖：

```powershell
pip install -r requirements.txt
```

或作为包安装（可选）：

```powershell
pip install -e .
```

## 快速开始

### 1. 离线演练（不需要机械臂、不需要 jkrc）

```powershell
python examples\demo_dry_run.py
```

### 2. 连接真机（先 dry-run 核对，再显式加 `--real`）

```powershell
python examples\demo_connect.py
python examples\demo_connect.py --real
```

### 3. 在自己的代码里使用

```python
from jakapak import JakaArm, config

arm = JakaArm(ip=config.ROBOT_IP, dry_run=True)  # 真机时改 False
arm.connect()
try:
    tcp = arm.get_tcp()          # [x, y, z, rx, ry, rz], 位置 mm, 姿态 rad
    print("当前 TCP:", tcp)
    arm.move_linear([tcp[0], tcp[1], tcp[2] + 20, tcp[3], tcp[4], tcp[5]], speed=20.0)
finally:
    arm.disconnect()
```

如果不 `pip install`，直接把 `jakapak/` 目录拷进项目，保证它在 `sys.path` 里即可 `from jakapak import JakaArm`。

## API 速查

| 方法 | 说明 | 参数 | 返回 |
|---|---|---|---|
| `JakaArm(ip=config.ROBOT_IP, dry_run=False, payload_kg=config.PAYLOAD_KG, rapid_rate=config.RAPID_RATE)` | 创建实例 | `dry_run=True` 时不连接、不导入 jkrc | — |
| `connect()` | 登录 → 上电 → 使能 → 设置倍率与负载（倍率/负载失败仅告警） | — | — |
| `enable()` | 重新使能机器人（拖拽模式结束后调用，确保能接收运动指令） | — | — |
| `get_tcp()` | 读取当前 TCP（法兰位置） | — | `[x, y, z, rx, ry, rz]`，mm / rad |
| `get_joints()` | 读取当前关节角 | — | `[j1..j6]`，rad |
| `move_linear(pose6, speed=config.SPEED_APPROACH, block=True)` | 直线运动；`block=True` 时轮询 `is_in_pos` 等待到位，超时 60s 则 `motion_abort()` 并抛异常 | `pose6` 6 元素，mm / rad；`speed` mm/s | — |
| `move_joint(joint6, speed=0.2)` | 关节运动（阻塞） | `joint6` rad；`speed` 倍率 | — |
| `servo_enable(on)` | 开 / 关笛卡尔伺服模式；开启后普通 move 会失效 | `bool` | — |
| `servo_p(pose6, step_num=1)` | 下发一个笛卡尔伺服目标点（8ms 周期流式调用） | `pose6` mm / rad；`step_num` | — |
| `motion_abort()` | 中止当前运动 | — | — |
| `drag_mode(on)` | 开 / 关手动拖拽模式 | `bool` | — |
| `disconnect()` | 关闭伺服 → 下电 → 登出（异常吞掉，保证执行完） | — | — |

## 单位与坐标系约定

- 位置单位 **mm**，姿态 / 关节单位 **rad**
- TCP = `[x, y, z, rx, ry, rz]`，其中 `(rx, ry, rz)` 为 JAKA 约定的 RPY 欧拉角，旋转矩阵顺序为 **ZYX**：`R = Rz @ Ry @ Rx`
- 刀尖朝下的常用姿态约为 `rx = ±π, ry = 0, rz 不变`
- 笛卡尔伺服 `servo_p` 第三个参数固定传 `[0, 0, 1]`（JAKA SDK 约定），`step_num` 默认 1

## 安全提示

- 真机操作前先站在**急停按钮**旁，周围无人员、无遮挡
- 先用 `dry_run=True` 核对所有目标坐标，再小幅度真机验证
- `move_linear(block=True)` 会等待到位，最长 60s；超时会 `motion_abort()` 并抛出 `RuntimeError`
- `drag_mode(False)` 之后如无法接收运动指令，请调用 `enable()`
- `servo_p` 只在 `servo_enable(True)` 与 `servo_enable(False)` 之间使用，并保证按固定周期流式下发；退出前务必关闭伺服
- `disconnect()` 会尽量关闭伺服、下电并登出，建议放在 `try ... finally` 中

## 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `servo_move_enable 失败: 返回 (-61,)` | 机械臂触发碰撞保护或处于不可伺服状态，先排查碰撞并恢复，再重试 |
| `move_linear 到位超时 (60s)` | 检查是否处于拖拽模式、是否已使能、目标点是否可达；驱动会自动调用 `motion_abort()` |
| `ImportError: 未检测到 jkrc` | 未安装 JAKA 官方 SDK 的 `jkrc.pyd`；离线测试请使用 `dry_run=True` |
| `set_rapidrate 跳过 / set_payload 跳过` | 仅告警不中断，表示当前控制器不支持或未授权该设置项 |

## 对接方式

1. **直接拷贝目录**：把 `jakapak/` 放进自己的工程，`from jakapak import JakaArm`
2. **pip 本地安装**：仓库根目录执行 `pip install -e .`
3. **修改默认参数**：直接改 `jakapak/config.py`，或在构造 `JakaArm(...)` 时传入 `ip / payload_kg / rapid_rate`
4. **离线测试**：`JakaArm(dry_run=True)`，无需 `jkrc` 与机械臂

## License

待定（LICENSE 文件暂未添加）。