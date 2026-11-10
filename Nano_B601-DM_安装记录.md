# Nano 上的 reBot B601-DM 环境安装记录

安装日期：2026-11-10（Asia/Shanghai）

## 1. 安装结果与范围

已在 Jetson Orin Nano Super 8GB 上安装并验证 B601-DM 的 LeRobot 基础环境。现阶段支持软件层面的驱动加载、标定/遥操作/录制/回放命令，以及视频编码和解码。

- 机械臂尚未到货，没有连接电机、执行标定或发送运动命令。
- 按要求未安装 Arm 102 的额外驱动及 `motorbridge-smart-servo`。
- 未安装 VLA 权重、训练额外依赖、ROS 2 或深度相机专用 SDK。
- 没有配置 A800 或启动远程推理服务。
- 没有重刷系统、升级 JetPack/CUDA 或改动原有 Python 环境的包。

主要依据：[Seeed Studio B601-DM LeRobot 教程](https://wiki.seeedstudio.com/rebot_arm_b601_dm_lerobot/)及其指定的 [Seeed LeRobot 仓库](https://github.com/Seeed-Projects/lerobot)、[B601 驱动仓库](https://github.com/Seeed-Projects/lerobot-robot-seeed-b601)。

## 2. 板子与系统

| 项目 | 检查结果 |
|---|---|
| 设备 | Jetson Orin Nano Super 8GB |
| 系统 | Ubuntu 24.04.4 LTS，aarch64 |
| NVIDIA 基础系统 | Jetson Linux R39.2.0，JetPack 7.2 系列基础系统 |
| 已有 CUDA Toolkit | 13.2.1 |
| Python | 3.12.3 |
| 存储 | 128GB 规格 NVMe SSD |
| SSH | 在本机运行 `ssh jetson`，连接 Nano 的 `isaac` 用户 |
| Wi-Fi | 已连接 `204_5G`；密码未收录在本文 |

Ubuntu 是操作系统，JetPack 是 NVIDIA 为 Jetson 提供的系统与计算软件套件，两者并不互斥。本次沿用已有系统。

## 3. 环境隔离与已有软件复用

安装前找到了已有机器人环境：

```text
/home/isaac/venvs/robot_gpu_20261010/
```

该环境已有 PyTorch `2.12.1+cu132`、OpenCV `4.14.0`、NumPy `1.26.4`。PyTorch 可复用，因此没有重新下载或安装 PyTorch。

本次没有额外安装 Miniforge/Conda，而是复用系统已有的 Python 和 venv，在以下位置建立独立环境：

```text
/home/isaac/rebot_lerobot/.venv/
```

新环境中的文件：

```text
/home/isaac/rebot_lerobot/.venv/lib/python3.12/site-packages/existing_robot_gpu.pth
```

引用了旧环境的 `site-packages`，用于复用 PyTorch 及其已有依赖；新环境自己的包优先加载。安装日志确认 pip 没有卸载旧环境中的包。

**后续使用这个新环境时，需要保留上述旧环境目录。**它是当前 PyTorch 的实际来源。

旧 OpenCV、NumPy 与本次 LeRobot 版本要求不一致，因此这两个库单独安装在新环境内，没有覆盖旧版本。这是兼容性所需的隔离安装。

## 4. 安装版本

| 组件 | 版本/来源 |
|---|---|
| LeRobot | 0.7.1，Seeed-Projects/lerobot，可编辑安装 |
| LeRobot 源码提交 | `d490e472a5d1a207cfe0255caaaf74b6d66e4656` |
| B601 驱动 | `lerobot-robot-seeed-b601==1.0.5` |
| MotorBridge | 0.5.6 |
| PyTorch | 2.12.1+cu132，复用旧环境 |
| Torchvision | 0.27.1，新环境内安装 |
| NumPy | 2.2.6，新环境内安装 |
| OpenCV | opencv-python-headless 4.13.0.92，新环境内安装 |
| PyAV | 15.1.0 |
| TorchCodec | 0.17.0 |
| Datasets | 5.2.0 |

LeRobot 安装了 `core_scripts` 所需的采集、硬件和可视化依赖，以及厂商 B601 插件。未启用 `all`、`rebot`、`smolvla`、`pi`、`groot` 或 `training` 等额外依赖组。

其中没有启用内置 `rebot` 依赖组，是因为它会同时加入 Arm 102 相关依赖；本次采用教程中的独立 B601 驱动插件。

当前 B601-DM 对应的插件类型名称为：

```text
seeed_b601_dm_follower
```

不要将它与其他版本教程中的 `rebot_b601_follower` 参数直接混用。

### 新增的系统包

| 包 | 版本 | 用途 |
|---|---|---|
| ffmpeg | 7:8.0.1-nvidia1 | NVIDIA 仓库的视频工具 |
| libavdevice60 | 7:6.1.1-3ubuntu5 | 补齐 TorchCodec 的 FFmpeg 6 运行库 |
| libavfilter9 | 7:6.1.1-3ubuntu5 | 上述运行库的依赖 |
| libpostproc57 | 7:6.1.1-3ubuntu5 | 上述运行库的依赖 |

APT 显示上述操作只新增包，没有升级或删除其他包。NVIDIA FFmpeg 安装时接管了少量已有 FFmpeg 开发包中的文件；安装后旧环境的 OpenCV/PyTorch CPU 功能检查仍通过。

## 5. 如何使用

先在本机终端连接 Nano：

```powershell
ssh jetson
```

下面的命令都在 Nano 终端运行：

```bash
source /home/isaac/rebot_lerobot/.venv/bin/activate
cd /home/isaac/rebot_lerobot/lerobot

python -m pip check
lerobot-calibrate --help
lerobot-record --help
```

每次打开新的 SSH 终端，需要重新激活环境。退出环境：

```bash
deactivate
```

无需执行 `conda activate`。安装 Python 包时使用当前环境的 `python -m pip`，避免装到其他环境。

### 机械臂到货后

再识别串口、核对电机与连接方式，然后进行标定。以下仅为到货后的命令参考，本次未执行：

```bash
lerobot-calibrate \
  --robot.type=seeed_b601_dm_follower \
  --robot.port=/dev/ttyACM0 \
  --robot.id=b601_dm \
  --robot.can_adapter=damiao
```

`/dev/ttyACM0` 只是示例，应替换为实际串口。当前用户已经属于 `dialout` 和 `video` 用户组，暂未添加设备权限规则或修改设备权限。

## 6. 验证结果

完成 14 项软件检查，退出码均为 0：

| 检查 | 结果 |
|---|---|
| LeRobot、PyTorch、Torchvision、OpenCV、NumPy 等导入与数组转换 | 通过 |
| B601-DM 插件注册、配置创建 | 通过，没有连接硬件 |
| `lerobot-calibrate --help` | 通过 |
| `lerobot-teleoperate --help` | 通过 |
| `lerobot-record --help` | 通过 |
| `lerobot-replay --help` | 通过 |
| `lerobot-find-cameras --help` | 通过 |
| 生成 6 帧合成视频，经 PyAV/OpenCV/LeRobot PyAV 解码 | 通过 |
| `python -m pip check` | 通过 |
| FFmpeg 启动 | 通过 |
| Arm 102 两项额外依赖未安装 | 通过 |
| TorchCodec 直接解码 | 通过 |
| LeRobot 默认视频解码路径 | 通过，补库后不再回退 |
| 旧机器人环境的 OpenCV 和 PyTorch CPU 功能 | 通过 |

另对安装前后四个环境的 `pip freeze --all` 进行了比较，包清单保持一致：

```text
/usr/bin/python3
/home/isaac/venvs/robot_gpu_20261010/bin/python
/home/isaac/jetson_orin_code/.venv/bin/python
/home/isaac/venvs/humanoid_policy/bin/python
```

### 尚未验证的内容

- B601-DM 实际串口通信、标定、力矩与运动。
- 实际摄像头取流和连续采集性能。
- Arm 102 遥操作硬件。
- A800 网络通信与 VLA 推理。
- Nano GPU 推理。安装前，旧环境已报告 `torch.cuda.is_available() == False`，并出现 `NvRmGpuLibOpen failed`；本次没有修复或变更 GPU 驱动，完成的是 CPU 可用的基础环境。

## 7. 空间占用

以下为安装完成后的测量，1GiB = 1024³ 字节：

| 内容 | 实测占用 |
|---|---:|
| 整个 `/home/isaac/rebot_lerobot` | 约 1.50GiB |
| 其中：新 Python 环境 `.venv` | 约 1.11GiB |
| 其中：离线安装包 `setup/wheelhouse` | 约 0.35GiB |
| 整个根分区已用空间的增加量 | 约 1.47GiB |
| 根分区剩余可用空间 | 约 63.15GiB |

项目目录大小和根分区增量统计口径不同，不应简单相加。旧环境中已有的 PyTorch 不计入新环境的体积。离线安装包暂时保留，方便复现，后续采集的视频与数据会额外占用空间。

## 8. 网络与时间处理

- 初始校园 Wi-Fi 未通过上网认证，下载先临时经本机 SSH 通道进行。
- 已按授权连接 `204_5G`；网线 SSH 连接保持可用。
- 清华镜像当时返回 HTTP 403；最终使用华为镜像下载包，并逐个与 PyPI 官方元数据中的 SHA256 校验值比较，随后离线安装。
- Python 下载曾因不可达的 IPv6 地址停滞，使用了仅作用于安装进程的 IPv4 下载方式，没有全局禁用 IPv6。
- Nano 初始时钟停在 1970 年，已校准到实际日期，保留原有 Asia/Shanghai 时区和 NTP 设置。
- 没有永久更改系统软件源、pip 源或设置全局代理。
- 安装结束后关闭本机临时下载代理和 SSH 转发。

## 9. 日志、版本清单与复查

Nano 上的目录：

```text
/home/isaac/rebot_lerobot/
├── .venv/                          新 Python 环境
├── lerobot/                        Seeed LeRobot 源码
├── Nano_B601-DM_安装记录.md         本文的副本
└── setup/
    ├── baseline.json               安装前各环境的包清单
    ├── constraints.txt             本次依赖版本约束
    ├── requirements-installed.txt  安装后的完整 Python 包清单
    ├── download-manifest.json      下载来源和 SHA256
    ├── wheelhouse/                 已校验的离线安装包
    ├── install-offline.log         成功安装日志
    ├── pip-installed.json          pip 安装报告
    ├── test-results.json           11 项基础检查
    ├── extra-test-results.json     3 项补充检查
    ├── old-environment-comparison.json
    ├── final-summary.json          汇总与空间测量
    └── verify_environment.py       基础复查脚本
```

无需机械臂即可复查基础环境：

```bash
/home/isaac/rebot_lerobot/.venv/bin/python \
  /home/isaac/rebot_lerobot/setup/verify_environment.py
```

复查脚本会重新生成少量合成视频与检查日志，不连接机械臂，也不上传数据。

将来准备 A800 环境时，以本文中的 LeRobot 提交与版本清单作为兼容性参考，再配置服务器端模型及推理组件。
