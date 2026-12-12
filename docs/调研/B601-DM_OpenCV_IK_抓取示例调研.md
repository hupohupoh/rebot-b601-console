# B601-DM OpenCV + IK 抓取示例调研

日期：2026-11-10。目标设备：Jetson Orin Nano Super 8GB；机械臂：reBot B601-DM。

## 结论

可以用 Seeed 的视觉抓取示例作为 B601-DM 的基础测试项目。它走 Python SDK 路线，不要求 ROS、LeRobot 或 VLA 训练。原版实际使用 YOLO、OpenCV、RGB-D 相机、手眼标定和 Pinocchio 逆运动学。

当前适合先做无硬件几何测试，再准备单独的抓取环境；不能直接把原始依赖清单安装到已有 LeRobot 环境中。

本次已经在 Nano 上运行官方几何模块的 6 项合成数据测试，全部通过。尚未运行 YOLO 实际推理、完整 IK 求解、真实相机或电机控制。

## 官方项目

- [Seeed B601-DM 视觉夹取教程](https://wiki.seeedstudio.com/rebot_arm_b601_dm_grasping_demo/)
- [reBot-DevArm-Grasp 仓库](https://github.com/Seeed-Projects/reBot-DevArm-Grasp)
- [项目中文说明](https://github.com/Seeed-Projects/reBot-DevArm-Grasp/blob/52714f61297f39a7b9f0d40b0a422e38362b800e/README_zh.md)
- [机械臂 Python SDK](https://github.com/Seeed-Projects/reBotArm_control_py)

本次审查版本：

| 仓库 | 提交 |
|---|---|
| reBot-DevArm-Grasp | `52714f61297f39a7b9f0d40b0a422e38362b800e` |
| reBotArm_control_py | `3524ebc5316985d6d74fe30269ae771fea715507` |

## 它怎样完成抓取

```text
RGB-D 相机：彩色图像 + 对齐深度图 + 相机内参
    ↓
YOLO 检测/分割目标
    ↓
OpenCV：最小外接矩形、短轴、物体截面
    ↓
深度反投影：像素位置 → 相机坐标中的三维抓取点
    ↓
手眼变换：相机坐标 → B601 基座坐标
    ↓
Pinocchio：逆运动学求关节位置
    ↓
Python SDK：移动到预抓取点 → 靠近目标 → 合爪 → 返回准备位
```

核心几何代码位于 `utils/ordinary_grasp.py` 和 `utils/transforms.py`。

该方法对适合平行夹爪抓取、能从深度图获得可靠表面深度的桌面物体更容易起步。YOLO 的普通检测框也能走几何流程，但分割或 OBB 能提供更合理的物体轮廓和朝向。

默认是眼在手上（Eye-in-Hand）方案：相机装在机械臂末端，标定出相机与末端的关系，运行时结合当前末端位姿得到相机到基座的变换。若使用固定在桌面上方的相机，需要确认并调整外参使用方式，不能直接套用默认手眼文件。

## 相机要求

原项目相机工厂只接受以下类型：

- `orbbec_gemini2`
- `realsense_d435i`
- `realsense_d405`

普通 USB RGB 摄像头不能直接替代原例的 RGB-D 相机：原例依赖深度图推算米制三维位置。仅做 RGB 检测可以另行运行视觉流程；若要用普通摄像头完成桌面抓取，需要新增平面标定、固定高度或其他距离估计方法，这属于改造。

本次检查 Nano 的 USB 设备和视频节点，未发现已接入的相机；相机型号尚待确定。

## 与现有环境的差异

| 项目 | 已装 LeRobot 环境 | 抓取示例原始要求 |
|---|---|---|
| Python | 3.12.3 | SDK 声明 `>=3.10,<3.12` |
| PyTorch | 2.12.1+cu132 | 固定 2.9.1 |
| Torchvision | 0.27.1 | 固定 0.24.1 |
| NumPy | 2.2.6 | 抓取 requirements 要求 `<2.0` |
| OpenCV | headless 4.13.0.92 | 标准 GUI 包 4.7.0.72 |
| IK | 未装 Pinocchio | SDK 要求 `pin>=3.9.0` |
| 平台 | ARM64 / Ubuntu 24.04 | README 的固定版本组合面向 x86_64 / Python 3.10 |

**不要在 `/home/isaac/rebot_lerobot/.venv` 中直接执行示例的 `pip install -r requirements.txt`。**它可能要求替换已经验证过的 NumPy、OpenCV、PyTorch 等版本。

### 原始依赖还有一处内部冲突

SDK 的 `pin>=3.9.0` 路线与抓取项目的 `numpy<2.0` 不一致。以 Pin 3.9.0 为例：

1. Pin 3.9.0 依赖 `cmeel-boost~=1.89.0`。
2. cmeel-boost 1.89.0 在 Python 3.10 上要求 NumPy 2.2 系列，在 Python 3.11 及以上要求 NumPy 2.3 系列。
3. 因此仅创建 Python 3.10/3.11 环境，并不能消除这组依赖冲突。

来源：[SDK pyproject.toml](https://github.com/Seeed-Projects/reBotArm_control_py/blob/3524ebc5316985d6d74fe30269ae771fea715507/pyproject.toml)、[Pin 3.9.0 元数据](https://pypi.org/pypi/pin/3.9.0/json)、[cmeel-boost 1.89.0 元数据](https://pypi.org/pypi/cmeel-boost/1.89.0/json)。

后续完整安装前，应在独立环境中统一 NumPy、OpenCV、Pinocchio 和 PyTorch 的兼容组合，先做依赖解析与导入验证。不能把 README 的命令等同于已经验证适用于这块 Nano 的安装脚本。

此外，原始 requirements 包括语音库与 CLIP。初期只做固定类别视觉抓取时，可研究裁剪这些非必要依赖；裁剪后的组合也需要验证。

## 运行入口和实际行为

| 入口 | 功能 | 是否连接/驱动机械臂 |
|---|---|---|
| `scripts/object_detection.py` | YOLO 视觉检测预览 | 视觉入口；运行前需核对相机和模型 |
| `scripts/ordinary_grasp_pipeline.py` | 检测、深度、抓取点和朝向预览 | 不连接机械臂，适合第一阶段相机测试 |
| SDK 的 `example/5_fk_test.py`、`example/6_ik_test.py` | 运动学示例 | 运行前继续核对入口行为；本次未执行 |
| `scripts/collect_handeye_eih.py` | 手眼标定数据采集 | 会使用机械臂，自动模式会遍历位姿 |
| `scripts/main.py` | 普通视觉抓取 | 会初始化机械臂并移动到准备位 |
| `scripts/set.py` | 抓取与放置 | 真机动作入口，初期不运行 |
| `scripts/grasp.py` | 可选 GraspNet 路线 | 需要额外模型/CUDA 依赖，初期不采用 |

### `--dry-run` 并非完全不运动

`scripts/main.py` 中的 `--dry-run` 只在 `_execute_grasp()` 里跳过抓取动作。主流程仍会创建机械臂对象、启动控制器、调用 `_move_ready()`；退出时还会进入释放/结束控制的清理流程。

因此没有机械臂时应选纯视觉脚本或本次的纯几何检查，不能用 `main.py --dry-run` 代替离线测试。

源码：[main.py](https://github.com/Seeed-Projects/reBot-DevArm-Grasp/blob/52714f61297f39a7b9f0d40b0a422e38362b800e/scripts/main.py)。

### DM 与 RS 配置

本次审查的 SDK 全局配置默认是：

```yaml
hardware_yaml: "rebotarm_rs.yaml"
```

将来用于你的机械臂时必须选择：

```yaml
hardware_yaml: "rebotarm_dm.yaml"
```

还需要核对串口和 DM URDF/TCP 配置。IK 可达性和关节限位不等于完整避障；普通抓取主流程没有提供完整的桌面碰撞规划。

## 这次已经完成的测试

只复制官方的 3 个纯几何工具模块到研究目录，没有安装 SDK、相机库、YOLO 或新的 Python 依赖，没有修改已装 LeRobot 环境。

研究目录：

```text
/home/isaac/rebot_grasp_research/
├── vendor/utils/               官方几何工具模块副本
├── source-manifest.json        来源、提交和文件哈希
├── smoke_geometry.py           合成数据检查
├── geometry-test-results.json  结构化结果
├── geometry-test.log           输出
└── geometry-smoke.png          合成输入的抓取可视化
```

6 项测试全部通过：

1. 1 米深度、中心像素反投影得到 `[0, 0, 1]` 米。
2. 矩形短轴抓取宽度估计有效，TCP 旋转矩阵行列式为 1。
3. 全零无效深度会被拒绝。
4. OpenCV 最小面积矩形拟合正常。
5. 相机到基座坐标变换和 8 厘米预抓取偏移正常。
6. 六维位姿与齐次变换往返转换一致。

宽度测试输入的理想矩形宽度为 0.1 米，输出约 0.092 米。原因是原算法使用截面像素的 5%/95% 分位数剔除边缘值，不是直接把整个检测框宽度当作夹爪宽度。

本次在 NumPy 2.2.6、OpenCV 4.13 环境中验证了这些纯几何模块；这不能证明完整项目所有依赖都兼容。

复查命令（Nano 终端）：

```bash
/home/isaac/rebot_lerobot/.venv/bin/python \
  /home/isaac/rebot_grasp_research/smoke_geometry.py
```

合成输入示意，非实际 YOLO 推理或真实相机结果：

![合成 RGB-D 与抓取几何检查](./rebot_grasp_geometry_smoke.png)

## 建议的测试顺序

1. **当前：纯几何计算。** 已完成，不需要机械臂、相机或 GPU。
2. **相机到位：纯视觉预览。** 单独配置抓取环境，先测 RGB/深度对齐、内参、YOLO 检测及抓取点。需要标准 GUI OpenCV 和可用显示会话；普通 SSH 不会自动显示窗口。
3. **运动学离线验证。** 安装并验证兼容的 Pinocchio/SDK，加载 DM 模型，用 FK→IK→FK 的位姿误差检查求解，不创建电机连接。
4. **机械臂到位：基础连接与坐标核对。** 先检查 DM 电机方向、零位、TCP 和米/弧度约定，再采集手眼标定。
5. **最后接完整抓取流程。** 先核对转换后的目标坐标、工作空间和预抓取点，再运行简单桌面目标的抓取测试。

建议先使用普通 YOLO/OBB 路线，暂不安装 GraspNet、语音模块或服务器推理。相机型号确定后再决定相机 SDK，避免重复安装。
