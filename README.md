# reBot B601-DM 示教控制台

中文上位机，运行在 Nano 上，在笔记本浏览器操作。提供示教录制、夹爪控制、演示审查、轨迹回放与 LeRobot v3 数据导出。默认是明确标识的模拟模式，不会自动连接或使能电机。

## 打开界面

本机 PowerShell，在本项目目录执行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\启动示教台.ps1
```

启动脚本使用现有 `ssh jetson`，启动 Nano 上的本机服务并建立 SSH 转发，然后打开浏览器。

也可手动建立转发：

```powershell
ssh -N -L 127.0.0.1:18765:127.0.0.1:8765 jetson
```

浏览器地址：[http://127.0.0.1:18765](http://127.0.0.1:18765)。保持网线和 SSH 通道连接。

## 第一次使用

1. 点击“模拟一条演示”。系统录制 6 秒合成轨迹和相机画面。
2. 录制结束，点击“审查这条演示”，选择成功保留或失败剔除。
3. 在“演示与回放”中选已保留片段。先“停止并保持”，再“回放并采集”。
4. 回放产生新的待审查片段；成功后再保留。
5. 在“数据集”中勾选片段，导出 train 或 validation。

模拟导出只进入 `exports/simulation`，带模拟来源信息，不能作为真实机器人训练演示。程序使用实际 LeRobot API 写出并验证数据，不生成伪造的数据集目录。

## 当前实机状态

### 只连接 USB 相机

机械臂未连接时，进入“设备设置”，软件会自动检测 USB 摄像头。在“前视相机”“腕部相机”下拉框选择对应设备，保存后到工作台点击“连接相机”。可以将某一路设为“不使用”；两路不能选择同一只相机。预览中保存新分配会直接更新画面，无需先关闭预览。

检测使用 V4L2 能力查询，元数据节点不会出现在选择框中。列表显示设备名称与当前 `/dev/videoN`，保存时优先使用 `/dev/v4l/by-id`，其次使用 USB 端口身份，避免插拔后的编号变化造成相机对调。拔掉的已选设备显示“未连接”，不会自动替换成另一只。设备设置打开时每 5 秒刷新，也可点“刷新设备”。

两只相机和达妙调试器通过同一 Type-C 拓展坞连接。实机使用 V4L2、MJPEG、1280×720，新录制目标为 30 fps。画面下的「采集」来自 Jetson 收到的新帧时间戳，「预览」来自当前浏览器实际绘制的新画面。浏览器可以跳过来不及显示的帧，录制独立读取采集缓冲。

当前工位灯光下，腕部 USB Camera 使用自动曝光、自动白平衡并关闭动态降帧。前视 IR-Camera 全自动约 20 fps，采集时固定曝光 33 ms。用两路同时拍摄的同一张白纸匹配白点，前视使用 4200 K、gamma 145、亮度 16、对比度 1、饱和度 100。配置按 USB 设备身份应用，预览和采集使用同一份相机图像。更换灯光后应重新核对白点；彩色物体的色准需用色卡另行验证。

### 试采与回读

在工作台打开两路相机、点击「读取关节」，再点击「试采 10 秒」。Jetson 将双路原始 JPEG、七个电机转角和采集时间戳保存在 `~/rebot_console_data/capture_tests/<本次编号>/`。完整片段包含 300 组观测及 `capture.json`，夹爪单位为电机转角 rad。试采不产生动作标签。

使用 Jetson 的 LeRobot 环境导出试采目录并逐帧校验视频：

```bash
~/rebot_lerobot/.venv/bin/python ~/rebot_console/scripts/export_capture_test.py \
  ~/rebot_console_data/capture_tests/072e26974e14432eaf14bd6ef5933742
```

### 检查达妙电机通信

工作台的「关节反馈」面板中点击「读取关节」，可以同时查看前视、腕部画面和七路实机转角。「关闭反馈」释放调试器。启动读取需要约 5 秒，角度沿用电机当前零位，单位为 rad，夹爪显示电机转角。控制台从各驱动器读取位置量程，按每个状态帧中的实际位置换算角度；反馈过期时清空读数。

Jetson 已安装独立的达妙 SDK。单通道 DM-USB2CANFD-S 使用 V2.0.0 固件，匹配 ARM64 `libdmcan 2.1.0` 和 Python 包 `dmcan-sdk 2.1.1`。在 Jetson 终端运行：

```bash
~/rebot_console_data/diagnostics/dmcan-2.1/venv/bin/python ~/rebot_console/scripts/check_dm_can.py
```

检查使用 USB 专用接口和经典 CAN 1 Mbps，要求通道空闲。程序临时打开调试器端终端电阻，依次读取六个关节和夹爪的模式、原始状态帧及接收时间戳。两轮验证通过后显示汇总。程序退出时恢复原通道参数和终端电阻设置。

### 机械臂

**网页已接入七台电机的实机只读反馈。** 使用者确认已完成关节标定。网页上的重力补偿与运动控制仍使用独立的 MotorBridge 控制路径。

真实控制工作进程和假 SDK 接口测试已实现，但必须在反馈新鲜度接口、零位/方向、夹爪端点、力矩与速度限制经过实机验收后才能使能。不要把配置中的验证标志改成 true 来绕过缺失接口。

`config/hardware.example.json` 只是未验收的配置示例，数值不代表已经适合这台机械臂。`scripts/setup_control.sh` 是可选的独立 SDK 安装脚本，本次未运行它；不会修改已有 LeRobot 环境。

网页“停止并保持”不等于实体急停。停止录制不会自动归零或断电。浏览器断开时会终止当前片段并请求保持，独立控制进程也有心跳看门狗；硬件断电、通信故障时不能保证仍有保持力矩。

## Nano 上的文件

```text
/home/isaac/rebot_console/          软件源码和测试
/home/isaac/rebot_console_data/     设置、原始演示、导出、日志
/home/isaac/rebot_lerobot/.venv/    复用原有 LeRobot 环境
```

服务默认只监听 `127.0.0.1:8765`，不会开放校园网控制端口。没有设置开机自动启动。

Nano 上检查或停止服务（模拟会话）：

```bash
python3 /home/isaac/rebot_console/scripts/manage_service.py status
python3 /home/isaac/rebot_console/scripts/manage_service.py stop
```

## 测试

本地纯软件测试：

```powershell
python -m unittest discover -s tests -v
node --check rebot_console/static/app.js
```

Nano 上的软件测试：

```bash
cd /home/isaac/rebot_console
/home/isaac/rebot_lerobot/.venv/bin/python -m unittest discover -s tests -v
```

服务启动后，运行完整模拟 HTTP→录制→回放→LeRobot 导出/加载测试：

```bash
cd /home/isaac/rebot_console
/home/isaac/rebot_lerobot/.venv/bin/python scripts/ssh_smoke.py \
  --report /home/isaac/rebot_console_data/ssh-smoke-report.json
```

这个测试只运行模拟模式，不连接电机；生成的文件永久标记为模拟。

## 数据规则

- 手拖标签：下一帧六关节位置＋当前夹爪请求；丢弃末帧。
- 回放标签：控制器的有效目标；同时保留实际反馈。
- 六关节单位为校准模型 rad，夹爪 0=闭合、1=张开。
- 未审查、失败、中断、反馈无效、图像缺失或时间异常的片段不能导出。
- 同源示教和回放不能跨 train/validation/test。
- 真实相机可以只配置一路；不会用复制图像伪造第二视角。
- 训练统计应只来自训练分组，验证集使用训练归一化。

## 实现参考与边界

- [Seeed 官方重力补偿控制器](https://github.com/Seeed-Projects/reBotArm_control_py/blob/3524ebc5316985d6d74fe30269ae771fea715507/reBotArm_control_py/controllers/gravity_compensation.py)：动力学与模式切换参考；固定源码版本，未复制未经本机验收的硬件参数。
- [LeRobot B601-DM 社区问题 #4858](https://github.com/huggingface/lerobot/issues/4858)：参考控制与录像分进程、重力前馈、退出行为和动作映射的实机经验；不是已验证本项目的证据。
- [社区手拖 LeRobot 数据集](https://huggingface.co/datasets/sotata/okura-kinesthetic-wrist-7d)：参考下一帧标签与手部遮挡问题；其机器人不同。
- [LeRobotDataset v3](https://huggingface.co/docs/lerobot/main/lerobot-dataset-v3)：使用现有 API 写入标准格式。

详细数据采集设计见同目录的 `B601-DM_重力补偿示教与VLA数据集方案.md`。
