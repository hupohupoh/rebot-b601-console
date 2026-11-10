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
