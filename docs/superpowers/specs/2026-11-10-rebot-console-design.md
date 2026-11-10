# reBot B601-DM 示教上位机设计

用户已确认重力补偿手拖与 VLA 数据采集方案，并要求制作清晰易用的上位机、参考社区实践、通过 SSH 测试。本文件将已批准方案落实为界面和接口设计。

## 范围

提供 Nano 本地运行的中文 Web 控制台，通过网线 SSH 端口转发在笔记本浏览器访问。实现模拟完整流程、实机 SDK 工作进程接口、相机取流、示教记录、审查、轨迹回放、LeRobot v3 导出。机械臂未到，不声称实机重补或运动已经验证。

## 界面

工业仪器风格，浅色高对比、青绿色主操作、红色停止并保持。左侧导航：工作台、演示与回放、数据集、设备设置、使用指南。顶部固定模式、设备连接与录制标识。工作台包含流程引导、两路相机、关节反馈、夹爪开合和录制控件。每个不可操作按钮有明确原因，错误显示中文，不依赖终端日志。模拟标识常驻；仿真相机、轨迹和导出不冒充真实采集。

## 运行与安全边界

服务默认绑定 127.0.0.1:8765，状态变更 API 使用页面会话令牌与同源验证。通过 SSH 转发访问，不默认开放校园网络端口。相机/编码与控制分开，不同时开两个 CAN 控制者。停止录制只结束 episode，停止运动切保持，不自动断力矩或归零。UI 心跳过期转保持，控制工作进程在主进程失联时自行转保持。网页停止不是实体急停。

实机需要显式服务启动开关和已验证的校准配置，包含 SDK/Python 路径、串口、方向/零位、关节范围和夹爪端点/限制。无配置时显示缺失项并禁止运动，不回退到模拟成功。控制器使用官方 SDK/MotorBridge/动力学模型的接口；接口测试采用假 SDK，真实硬件另行验收。

## 数据协议

原始 episode 目录包含 meta.json、frames.jsonl 和 frames/{camera}/000000.jpg|png。每帧 timestamp 相对 episode 起点；state、action 均为 7 维浮点值；额外保留 requested_action、反馈有效性、模式、相机时间戳。canonical 六关节为模型 rad，夹爪 0=闭、1=开。metadata 包含 task、simulation、source_demo_id、collection_kind(teaching/replay)、success 和 review 状态。

手拖原始数据转换 action 时使用下一帧臂位置和当前夹爪请求，丢弃末帧。回放记录控制器有效目标。导出禁止未审查、失败、时间异常、缺帧及同源 train/val 泄漏；模拟数据只可导出到明确标识的模拟目录，永不写入真实训练集。LeRobot API 负责 v3 文件结构，使用现有 Nano venv；本地缺库时返回可理解的缺依赖信息，不生成假的 v3 数据。

## 模块

- rebot_console/app.py、server.py：会话状态机、录制时钟、HTTP API。
- rebot_console/control.py、sdk_worker.py：模拟/SDK 桥接和独立控制进程。
- rebot_console/cameras.py：相机缓存、模拟图像、设备枚举。
- rebot_console/storage.py、exporter.py：episode、质量检查、分组、LeRobot 导出。
- rebot_console/static：无构建依赖前端。
- tests：状态机、控制互斥、数据、导出与 HTTP 端到端测试。
- scripts：SSH 部署、启动和测试。

## 证据来源

参考官方 GravityCompensation 控制器和 manual 标定、LeRobot issue #4858 的分进程控制/录像和映射问题、社区 okura-kinesthetic-wrist-7d 的 next-frame 标签与遮挡说明。保留来源记录，不复制社区未证实适用于本机的控制参数。现有 LeRobot 环境保持独立。

## 验收

本地 unittest 测试、Nano SSH 上相同测试、模拟录制→停止→审查→回放→导出→LeRobot 加载检查；浏览器操作及截图验证中文状态、错误、禁用规则和窄屏。已有环境 pip check 保持通过。实机与相机未接时明确标为未验证。
