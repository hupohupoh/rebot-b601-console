# reBot B601-DM VLA 推理工作台

中文上位机运行在 Jetson，浏览器默认打开推理工作台。首页完成设备连接、显式使能、手拖摆位、保持和推理启停。回放联动双路画面、实测角度与下发指令。设置用于配置模型服务、执行约束、相机与夹爪。静态资源和字体随应用分发。

本项目实机为全臂 48 V 电机，J1 使用达妙 DM4340 48 V。逐轴配置以本机核对结果为准，见 [项目实机配置](AGENTS.md)。

## 打开界面

在 Jetson 桌面双击「Rebot B601 示教控制台」。快捷方式启动本机服务，建立到 `wmh` 的推理端口转发，并打开 `http://127.0.0.1:8765/#workspace`。它使用 Jetson 上的 SSH 配置，不依赖 Windows 的推理转发。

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

桌面原有的 `/#workspace` 地址会打开新版主页。原示教、数据集与导出工具在 `/teaching`，旧监看工具在 `/monitor`。

点击「单次推理」会用当前双路画面与七轴观测请求模型，机械臂保持当前姿态。点击「开始实机运行」后，系统重新采集观测、推理并下发指令，同时记录双路画面、七轴反馈和下发指令。每次推理返回的完整动作块保存在该次运行的 `predictions.jsonl`，包括跳过或拦截的动作。`frames.jsonl` 里的 `prediction_id` 和 `action_index` 可以定位每步使用的原始输出，六轴单位为 rad，第七维为开度。策略开度低于 0.5 时闭合，达到 0.5 时张开；夹爪使用示教配置的固定扭矩和开合截止位置。点击「回放」可拖动时间轴或逐帧检查。历史运行缺失的字段会显示为空。实机控制需要服务以 `--allow-hardware` 启动。

### 本机模拟验收

在工作区根目录执行以下命令，打开终端显示的地址。模拟模式使用隔离的临时目录、软件机械臂、模拟相机和本地 CPU 策略，页面右上标明「模拟控制台在线」。默认模型可直接检测并运行。关闭进程后，本次模拟记录随临时目录清理。

```powershell
python tests/workbench_fixture.py --preview --port 8876
```

浏览器回归使用 `node tests/workbench_flow.cjs`，需要 Playwright 和 Chromium，可用 `CHROMIUM_PATH` 指定 Edge 路径。浏览器测试会自行启动独立的模拟进程。

素材清单、复用比例的计数方式和各页面验收场景见[工作台界面验收](docs/VLA工作台界面验收.md)。

## 从 Jetson 连接推理服务器

1. 打开 Jetson 工作台并在主页选择模型，点击「连接服务器」。默认模型通过 Jetson 上的 SSH 别名 `wmh` 建立或复用隧道。
2. 点击「运行显卡」查看各卡的已用、可用显存和 GPU 利用率。选择一张满足显存要求的卡后，点击「启动模型」，等「推理程序」显示「已就绪」。工作台通过 SSH 启动用户服务，并自动检测模型。换卡要先关闭当前模型。自定义服务地址可在「设置 → 推理服务」保存，使用「检测模型」检查。

   | 模型 | 服务地址 | 模型标识 |
   | --- | --- | --- |
   | SmolVLA 全量微调 | `http://127.0.0.1:18067` | `smolvla_005000` |
   | PI0.5 LoRA | `http://127.0.0.1:18065` | `pi05_005000` |

3. 接好实机与双相机，连接设备并确认七轴反馈。托稳机械臂后点「使能」。需要手动摆位时点「进入重力补偿」，等到「可手拖」后摆到目标姿态，再点「锁定当前姿态」。单次推理通过、人员离开工作区后点「开始实机运行」。点「停止并保持」会保持当前位置，要解除驱动力矩时，先支撑机械臂再单独点「失能」。
4. 结束推理任务后，点击「关闭模型」停止由工作台启动的远端进程。外部启动的服务会标记「外部进程」。

主页左下的「延迟」显示双路最新帧在 Jetson 上的帧龄、HTTP 健康检查往返、推理请求往返和服务器计算耗时。

Jetson 上可用以下命令从实机录像抽取三组同步观测，验证模型返回的动作。结果包含六轴弧度和 J7 开度，并给出换算成角度的首步。验证期间保持机械臂失能。

```bash
cd ~/rebot_console
~/rebot_lerobot/.venv/bin/python -m scripts.check_recorded_inference 20261127T143333_ea56bf3e
```

## 使用原示教控制台

打开 `/teaching` 后，可以分别打开相机、读取关节反馈，再进行 10 秒试采。R 开始录制，Q 结束本段，空格标记关键帧。夹爪在控制就绪后支持 J 张开、K 闭合。九宫格任务可在段间点击「重录上一段」，再按 R 重录该目标。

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

详细数据采集设计见 [`docs/项目预案/B601-DM_重力补偿示教与VLA数据集方案.md`](docs/项目预案/B601-DM_重力补偿示教与VLA数据集方案.md)。
