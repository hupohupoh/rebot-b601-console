# reBot 示教上位机与 SSH 测试记录

日期：2026-11-10。设备：Jetson Orin Nano Super 8GB，连接别名 `jetson`。

## 可用入口

- 浏览器：[http://127.0.0.1:18765](http://127.0.0.1:18765)
- 本机启动脚本：`启动示教台.ps1`。
- 使用说明：同目录 `README.md`。
- Nano 软件：`/home/isaac/rebot_console`。
- Nano 数据与日志：`/home/isaac/rebot_console_data`。

服务监听 Nano 的 `127.0.0.1:8765`，经 SSH 转发到笔记本的 18765 端口；没有向校园网开放控制端口，没有设置开机自动使能。

## 本次交付

- 中文工作台、相机预览、关节反馈、夹爪目标、录制与停止。
- 模拟手拖与一键 6 秒演示，明确的模拟标识与独立目录。
- 演示审查：录制画面双视角、时间轴、仅播放画面的播放/暂停、成功/失败与备注。
- 轨迹回放并录制新 episode，来源关联、失败及中断标识。
- LeRobot v3 导出、单/双相机 schema、下一帧标签、数据质检、同源分组保护。
- 独立 SDK 控制进程实现、反馈/心跳/边界检查、有效动作与请求动作分别记录。
- 本机启动脚本、Nano 服务管理脚本、测试脚本、未验收的实机配置示例。

软件界面和模拟流程已验证。**真实机械臂运动没有验证，也没有开放使能。**

## 测试证据

### 自动化检查

本机与 Nano 均运行：

```text
python -m unittest discover -s tests -q
Ran 52 tests
OK
```

覆盖状态转换、异常重连、故障录制中断、回放失败保持、无效目标、SDK 假接口、心跳、有效控制目标、逐帧时间、图像、审查、来源隔离、同源 train/validation 泄漏，以及 HTTP 会话和跨站操作拒绝。

JavaScript：

```text
node --check rebot_console/static/app.js
通过
```

Nano 原有环境：

```text
/home/isaac/rebot_lerobot/.venv/bin/python -m pip check
No broken requirements found.
```

### SSH 端到端

通过 SSH 启动软件并调用实际 HTTP 服务：

```text
模拟示教录制 → 人工审查接口 → 模拟轨迹回放并录制
→ 成功审查 → 实际 LeRobotDataset v3 写入
→ LeRobotDataset 重新加载 → 验证图像及 7 维 state/action
```

最新完整测试：手拖模拟 120 帧、回放采集 118 帧，导出/重新加载 118 帧。先前一次同流程也验证过 120 帧导出/加载。采样调度及末帧处理使不同次模拟略有帧数差异，未用填充帧凑数。

最新导出目录：

```text
/home/isaac/rebot_console_data/exports/simulation/local__b601_block_to_tray/train/20261110T130715_089a59eb
```

此外，浏览器实际勾选片段并导出成功，输出 118 帧：

```text
/home/isaac/rebot_console_data/exports/simulation/local__b601_block_to_tray/train/20261110T132240_c52ff2f2
```

这些数据均为合成测试，标记 `simulation=true`，机器人类型为模拟来源；不能当作真实 B601 演示。报告在：

```text
/home/isaac/rebot_console_data/ssh-smoke-report.json
```

### 浏览器检查

- 真实访问 SSH 转发的 Nano 页面，不是静态 mockup。
- 一键模拟演示能录制、结束并出现审查入口。
- 两路实时模拟图像均加载，分辨率 320×240。
- 审查中的两路录制画面均加载；播放时帧号/时间轴推进。
- 录制画面预览只发 GET，不触发机械臂运动。
- 浏览器导出按钮成功调用后台并得到标准数据集。
- 页面无未捕获 JavaScript 异常。
- 桌面 1440px 和窄屏 390px 没有横向溢出，停止并保持入口可见。
- 本机 Windows PowerShell 启动脚本已执行 `-NoBrowser` 检查，服务及转发可达。

截图：

![工作台](./artifacts/console-workspace.png)

![录制画面审查](./artifacts/console-review.png)

## 实机限制，必须保留

当前 MotorBridge 0.5.6（官方 SDK 锁定版本 0.5.0 也相同）的 Python `MotorState` 和 ABI `CState` 没有逐电机反馈时间戳或接收计数。`get_positions()` 可以读到缓存，甚至在缺失时返回默认值；调用完成不等于新反馈到达。

因此真实使能需要补齐并验证反馈新鲜度接口，再完成 DM 模型、零位/方向、关节范围、夹爪端点、增益与力矩/速度限制的现场验收。示例配置验证标志保持 false。**本次没有通过伪造时间戳、自动改标志或降级检查来让实机按钮看起来可用。**

SDK 工作进程在假 SDK 上验证了协议、映射、限幅、目标保持与异常分支；这些测试不构成真实 B601 的动力学或安全认证。网页停止也不替代实体急停。

没有连接/使能电机、写电机零位、执行自动归位、安装 Arm 102 或改动旧机器人依赖。独立控制 SDK 的可选安装脚本尚未执行。

## 社区与官方参考

- [B601-DM 社区实机反馈 #4858](https://github.com/huggingface/lerobot/issues/4858)：控制与录像分进程、重力前馈、退出和动作映射问题。
- [该作者的实现分支](https://github.com/ErykHalicki/lerobot/tree/b601-dataset-robot-config)：用于核对实现方向，不代表本应用已获其验证。
- [官方重力补偿](https://github.com/Seeed-Projects/reBotArm_control_py/blob/3524ebc5316985d6d74fe30269ae771fea715507/reBotArm_control_py/controllers/gravity_compensation.py)：动力学控制参考。
- [社区手拖数据集](https://huggingface.co/datasets/sotata/okura-kinesthetic-wrist-7d)：下一帧动作标签和手部遮挡经验，机器人不同。
- [LeRobot v3](https://huggingface.co/docs/lerobot/main/lerobot-dataset-v3)：实际使用的导出 API。

## 建议现在如何用

先打开工作台，点“模拟一条演示”，练习录制、审查画面、成功保留、停止并保持、回放采集、导出。机械臂和相机到货后，从只读反馈和标定验收开始，再开放真实重补采集，暂不直接执行模型控制。

## UI 精简更新（2026-11-10）

界面改为黑白灰，蓝色仅用于录制、导航选中标记与键盘焦点。移除宣传标题、英文副标题、流程装饰及重复提示；保留模式、故障、录制前置条件、审查与导出结果。模拟画面以灰度预览，原始数据和真实相机颜色不变。

已通过 SSH 同步三份前端文件并核对 SHA256；JavaScript 语法检查通过。浏览器验证页面导航、双路审查画面与质量结果；390px 页面无横向溢出，停止按钮可见，无 JavaScript 异常。

![黑白蓝界面](./artifacts/console-monochrome.png)

## Type-C 拓展坞与自动检测更新（2026-11-23）

本次设备均已通过同一拓展坞识别：IR-Camera（090c:337c）、USB Camera（0bda:5844）、达妙 DM-USB2CANFD-S（34b7:6877）。Type-C 当前为 host，未修改系统 USB 角色配置。用户确认机械臂已接 CAN 并上电；软件没有使能机械臂。

### 相机分配

设备设置自动扫描 V4L2 视频采集节点，过滤元数据节点。前视和腕部改为名称下拉框，支持“不使用”。名称后显示当前 video 节点，保存 by-id 稳定身份，缺失设备不自动替换。设置页每 5 秒刷新，支持手动刷新；独立预览中保存分配会直接更新画面。

保留用户此前选择：前视 IR-Camera，腕部 USB Camera。本次插拔后对应 video0、video2，与此前编号相反；保存稳定身份后不依赖这两个编号。

已验证：

- 浏览器实际下拉选择、保存、两路互换、只使用一路，然后恢复用户选择。
- 重启服务后相机分配保持；相机预览不会连接机械臂或开放关节/夹爪/录制。
- 两路各连续获取 20 次 JPEG 样本，均为 640×480，各 20 个不同图像散列；期间设备扫描始终返回两只相机。
- 两路取流和调试器同时挂在拓展坞上，USB 设备均保持可见。
- 本机和 Nano 均 67 项软件测试通过；JavaScript 语法检查通过，pip check 无损坏依赖。
- 390px 设置页无横向溢出。未上传真实相机画面。

相机测试 JSON：`/home/isaac/rebot_console_data/hub-camera-test-report.json`。

### 达妙调试器测试结果与边界

通过 USB 枚举、cdc_acm 驱动、dialout 读写权限和串口只读打开测试。为 USB 专用接口增加仅匹配 34b7:6877 的 plugdev 权限规则：`/etc/udev/rules.d/70-rebot-damiao-usb.rules`。

从厂商 [DM Device SDK](https://github.com/dmBots/dm-device-sdk/tree/36a8b3971dc35608701d128f353a32cad3ee6cdb) 获取 v1.1.0 ARM64 库，校验 Git blob 与 SHA256，放在 `/home/isaac/rebot_console_data/diagnostics/dm-device-v1.1.0/`，没有升级或替换原有 Python 包。库 SHA256：`4a73c8ec7d64342f0d0a1156d5102f519c5f176fb23696740f254fe6492c3f2a`。

SDK 能枚举一台单通道适配器并打开，但读取结果异常：版本字节为 `41 55 53 02`，查询通道 0 却返回通道 10、CAN 波特率 0 等异常值。关闭设备时出现 `free(): invalid next size (fast)`。使用厂商同版头文件编译原生 C++ 再现同样问题，且通道输出缓冲区保护字节未被改写；不能据此认定具体固件故障，也不能把异常参数用于控制。

没有调用 CAN 帧发送、CAN 通道使能、波特率设置、寄存器写入、电机使能、归零或运动接口。电机 CAN 回包没有通过验证。后续需匹配该型号的 SDK/固件接口并解决原生库异常，再继续只读电机查询；此次没有刷写固件。

### 2026-11-23 续测 · 七台电机的实机只读通信

厂商 Gitee 发布仓提供了匹配这块板的 2.x SDK。实机读出 `USB2CANFD_S V2.0.0 [386297c Oct 10 2026 20:31:35]`。旧库只返回了版本应答开头的几个字节。使用 ARM64 `libdmcan 2.1.0` 和 Python 包 `dmcan-sdk 2.1.1` 后，连续三次独立打开、读取通道参数、关闭并正常退出。[达妙 SDK 发布仓](https://gitee.com/kit-miao/dm-device-sdk) · [Python 包与兼容说明](https://pypi.org/project/dmcan-sdk/2.1.1/)

- Jetson 安装目录为 `~/rebot_console_data/diagnostics/dmcan-2.1/`，含独立虚拟环境、ARM64 库、原始测试日志。库 SHA-256 为 `083638975442f48c845c6b8529f63d15169925b7fca50a029a339f91ea6ede85`，wheel 为 `6dc5ed843a4d6c9e2187eaabcc76f580e69f52bb22d1f66f999ca9925a34e534`。
- 适配器配置为通道 0、经典 CAN、1 Mbps、采样点 75%。内部回环收到测试帧。初次外部查询无有效应答，在正常模式、单次发送且临时启用调试器端终端电阻的组合下，七个标准地址均有真实回包。原有终端电阻设置为关闭。两路相机可继续独立预览。
- 对地址 `0x01–0x07` 逐台读取控制模式寄存器及状态帧，按实际接收事件、反馈 ID `0x11–0x17` 和帧内容匹配。两轮中每台的适配器接收时间戳均有更新。七台返回模式值 2、状态码 0。这里的时间戳属于调试器接收帧，未与相机时钟对齐。[Seeed 电机地址表](https://wiki.seeedstudio.com/cn/rebot_b601_dm_getting_started/)
- 查询只涉及读取模式和刷新状态。测试结束时关闭 CAN 通道，恢复位定时、重发设置及终端电阻。电机使能、参数写入、固件更新、运动控制均未执行。只读复测命令见 README，首次完整双轮原始日志为上述目录中的 `motor-feedback.log`。

### 2026-11-23 · 双路 720p30 采集与曝光复测

原工作台每 300 ms 请求一张图片，浏览器两路均实测 3.33 fps、640×480。更新后实机申请 1280×720 MJPEG，浏览器绘制帧率与 Jetson 采集帧率分别显示。实机试采同步保存双路原始 JPEG、七路电机转角、相机采集时间和关节反馈时间。

首段试采的固定 16.6 ms 曝光导致前视偏暗、腕部近全黑，已在 Jetson 标记为曝光不合格。重新测试时，腕部使用自动曝光并关闭动态降帧；前视全自动约 20 fps，改用 33 ms 曝光和相机端 gamma 260。修正后的 10 秒样片每秒抽测一次，灰度均值前视约 131，腕部约 131（0–255）。

| 最终实机样片 | 前视 | 腕部 |
|---|---:|---:|
| 原始图像规格 | 1280×720 | 1280×720 |
| 不同 JPEG 数 | 300 | 300 |
| 按原始采集时间计算的帧率 | 29.98 fps | 30.01 fps |
| 最大相邻帧间隔 | 36.10 ms | 36.18 ms |
| LeRobot 视频逐帧解码 | 300 帧 | 300 帧 |

七台电机各有 300 个不同的反馈时间戳。最大双相机采集时差为 10.71 ms，最大相机与关节采样时差为 24.10 ms。LeRobot 回读首帧、中间帧和末帧均得到双路 3×720×1280 图像，全部七维关节数据与原始记录相符。样片为实机只读观测，未写入动作标签，也未对抓取效果进行验收。

Jetson 最终样片目录为 `~/rebot_console_data/capture_tests/072e26974e14432eaf14bd6ef5933742/`。其中 `lerobot/` 是已校验的数据集，`verification.json` 保存逐路帧率、帧数和时差。Git 仓库只包含代码与测试记录。
