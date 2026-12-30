# Touch × JAKA Zu7 实机跟随

2026-12-30 17:57 实机对照存档。保留此时的 Unity、单连接 jkrc Bridge、Touch 输入处理和 NLF A/B 实验入口。F4 常规跟随仍用笛卡尔 NLF。下文按时间倒序记录，旧版参数仅描述当时的版本。

## 12 月 30 日同轨迹对照

[实测报告](Fluent%20Simulation/output/Zu7Tool/NLF-AB/实机对照-1729A-1757B.html) · [汇总数据](Fluent%20Simulation/output/Zu7Tool/NLF-AB/实机对照-1729A-1757B.csv) · [A 原始日志](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261230_172945_align_40204.csv) · [B 原始日志](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261230_175748_align_40520.csv)

A 取 17:29 日志中完整的 NLF 段，B 取 17:57 关闭滤波的完整段。两段各 4,701 点。定点后关节角反算法兰的 5.2 Hz 分量由 0.03739 mm 降至 0.00134 mm。实验使用预规划轨迹和工具 0，不能据此认定实时手控效果或刀尖精度。HTML 请下载后打开。工作日志仅同步项目条目，部分本机附件未打包。

## 21:45 发令平滑与停手反馈

本次保留控制柜笛卡尔 NLF。平移上限为 150 mm/s、600 mm/s²、4000 mm/s³，姿态上限为 30 °/s、150 °/s²、1500 °/s³。尚未切换速度前瞻。

- 平移和姿态的启动死区分别为 1 mm 和 5°。Bridge 用最近三拍姿态平滑转动，用四拍内的距离变化提前减速。待发转角上限为 0.48°，含平滑窗口。XYZ 仍会追赶已给出的目标。
- F5 单次对齐单独使用 5 秒反馈等待，F4 沿用跟随时限。松键退出伺服，重按从当前刀尖位姿开始。
- [21:45 实机记录](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261229_214529_align_46164.csv) 共 3354 条运动指令，全部返回成功。358 条连续相同位姿下，EDG 回报的 TCP 空间跨度仍达 0.691 mm。固定 1 秒后，Z 轴相隔 0.288 秒的 196 对读数重合。EDG 反馈无法代替外部刀尖测量。
- 下载后打开[工作日志的 21:45 实机结果](Fluent%20Simulation/output/Zu7Tool/工作日志.html#zs-latest)查看曲线。[分析脚本](Fluent%20Simulation/Tools/Zu7Bridge/analyze_hold.py)可直接读取 CSV。新版 follow 行的第 30–32 列记录待发角度、舍弃角度和姿态跟随状态，第 33–44 列为同帧的六轴角度和速度。

## 20:03 姿态提速与停笔跟随

[本轮实测记录](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261229_200343_align_41972.csv) 包含两次按键跟随，共 3,472 条 EDG 运动指令，均返回成功。结束时确认下使能。平移参数保持原值，旋转 NLF 使用 30°/s、150°/s²、1500°/s³。

本版按四元数相对转角过滤 0.12° 以内的微抖，没有 5° 起转门槛。Bridge 最多保留两个周期（0.48°）的待发转角，该数值不代表机械臂的制动距离。超出发令能力时会舍弃部分转角，仅在继续转笔时修正。第一段快速动作中，笔和实测姿态的角度差峰值为 49.05°。follow 行末两列分别为待发转角和本周期舍弃转角，单位均为度。

## [19:27 六自由度实测基准](https://github.com/aiking76/jaka_touch_realtestsus/commit/c9e9c5b8f16c5fd2f0b27e3cea3c0a8d64654637)

[19:27 实机记录](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261229_192735_align_25016.csv) 包含 26.61 秒、3,158 条发令。最大实测姿态变化 35.75°。在 9.709–11.712 秒内，TCP 旋转 17.01°，手部平移目标最大跨度为 0.49 mm，控制柜反馈的 TCP 最大跨度为 0.97 mm。实体刀尖精度还取决于工具标定。

本次角速度、角加速度、角加加速度分别为 10°/s、40°/s²、400°/s³。快速转动时角度偏差最高达 42.36°，手停后仍会追赶。该基准提交保留优化前的实测行为。Unity 和 Bridge 必须配套使用，Bridge 另需 SciPy（现场 1.16.3）。

## 早期 XYZ 跟随记录

下载后打开 [工作日志](Fluent%20Simulation/output/Zu7Tool/工作日志.html)，选择 2026-12-29，查看 18:58 条目、原始截图和完整对照表。两次手部轨迹和采样时长不同。

| 指标 | [18:45 · servo_p](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261229_184501_align_15328.csv) | [18:58 · edg_servo_p](Fluent%20Simulation/Tools/Zu7Bridge/Logs/20261229_185800_align_19336.csv) |
|---|---:|---:|
| 发令间隔中位数 | 16.08 ms | 8.06 ms |
| SDK 发令耗时中位数 | 10.151 ms | 0.063 ms |
| 发令间隔 P95 | 18.34 ms | 8.61 ms |
| 跟随偏差中位数 | 26.67 mm | 10.80 mm |

18:58 单次跟随持续 25.17 秒，3,086 条 EDG 发令均返回成功，未发现此前的长时间停滞。快速移动时最大目标偏差仍有 93.42 mm。会话结束后日志确认下使能。

## 版本与依赖

- [Bridge 源码](Fluent%20Simulation/Tools/Zu7Bridge/zu7.py)已切换为六自由度版本。18:58 使用 EDG 模式 0、8 ms、笛卡尔 NLF（150 mm/s、600 mm/s²、6000 mm/s³），取消了 25 mm 指令超前裁剪。
- 已移除一次性 EDG 试跑标记。当前默认使用 edg_servo_p。
- [Unity 工程](JAZK%20Zu7)使用 2022.3.62f3c1。工程保留现场绝对路径。请核对 Packages/manifest.json 中 Editor Coroutines 1.0.0 和 URDF Importer 0.5.2-preview 的本地依赖，以及 Zu7TouchPreview.cs 中 Python 和 Bridge 的位置。
- 本机使用 JAKA SDK V2.3.4 x64，Touch 插件目录为 Assets/TouchPreview/Plugins/x86_64。厂商 SDK、HapticsDirect.dll 和 hd.dll 需从授权安装目录提供。Python 封装来自 [jakapak 9004beb](https://github.com/aiking76/jakapak/tree/9004bebd9a48589644bd78eae4e20434f7fbc621)。
- 工作日志保留本项目的历史对照记录。本快照附九份 CSV，其他历史附件和厂商头文件仍指向原工作区。

此版本用于实机研发，启动前应由现场操作员核对工作空间、工具、控制器和急停状态。
