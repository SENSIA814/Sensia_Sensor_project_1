# S600 七传感器工作台

在 Linux PC 通过 SSH 查看五台相机、独立惯导和三维激光雷达。机器人上的算法可直接通过 Python 或 ROS 2 使用原始数据。下图采自 12 月 3 日七台设备同时工作的十分钟压力测试。

[![十分钟压力测试中的七设备工作台，头部 RealSense 和底盘 OAK 均以 USB 3 接入](../assets/ui/20261203-stress/pc-overview.webp)](../assets/ui/20261203-stress/pc-overview.webp)

[PC 首次启动](../README.md#首次打开工作台) · [板端环境与 Python 入口](sensors/README.md) · [完整 ROS 2 话题表](sensors/ROS2_TOPICS.md) · [本次压测数据与素材](validation/2026-12-03.md)

## 七台设备逐台查

| 设备及独立 README | 可调用的数据与功能 |
|---|---|
| [头部 RealSense（SDK D455）](sensors/head_d457/README.md) | USB 3，本次 RGB 640×480 @ 60 Hz，深度和两路红外 640×480 @ 30 Hz；彩色点云、对齐深度及运动流。 |
| [胸部 D430](sensors/chest_d430/README.md) | 640×480 @ 30 Hz 深度和左右红外；无纹理 XYZ 点云。 |
| [底盘 OAK-D Pro AF](sensors/chassis_oak_d_pro/README.md) | USB 3，本次彩色 640×360 @ 60 Hz、深度与双目灰度 640×400 @ 30 Hz；彩色对齐深度、XYZ 和 BMI270。 |
| [左腕 RGB](sensors/left_wrist_rgb/README.md) | 左腕 USB 端口，1280×720 @ 60 Hz MJPEG、按需解码的 RGB 和 V4L2 控制。 |
| [右腕 RGB](sensors/right_wrist_rgb/README.md) | 右腕独立 USB 端口、图像话题和曝光控制；与左腕可同时采集。 |
| [N300 PRO](sensors/n300_pro/README.md) | 500 Hz 惯性测量与 ESKF 姿态、磁场、温度、气压、HI91 帧和滤波诊断。 |
| [Livox MID360](sensors/mid360/README.md) | 约 10 Hz 三维激光点云、逐点时间、反射强度、标签和约 200 Hz 的雷达 IMU。 |

在每份设备 README 中按完整话题名查消息类型和 QoS，可复制 Python 单设备与套件调用示例。ROS 图也提供可下载的节点清单，涵盖发布与订阅、服务、参数名和消息字段。[实机接口图谱 JSON](sensors/ros2-graph.json)

## 底盘 OAK-D Pro AF 的工作台界面

打开 PC 工作台，选择底盘 **Chassis OAK-D Pro AF**，可以同时查看 RGB、原生深度和左右两路校正灰度。截图来自更换相机后通过 SSH 连接 S600 的工作台，现场画面和设备标识已作公开展示处理。

[![底盘 OAK-D Pro AF 实机画面页，显示 RGB、原生深度、左目和右目灰度](../assets/ui/current/oak-images.webp)](../assets/ui/current/oak-images.webp)

**这张截图的采集档位**　拍摄底盘界面时，S600 报告 USB HIGH（USB 2.0，480 Mbit/s）。驱动将 RGB、原生深度和两路灰度都设为 10 fps。彩色图为 640 × 360，原生深度和两路灰度为 640 × 400。板端 Python 和 ROS 2 以 `chassis_oak_d_pro` 访问同一台相机。[底盘 Python 和 ROS 2 示例](../oak_camera/README.md) · [完整实机图册](../README.md#实机界面图册)

## 从深度图到三维点云

点云页把底盘原生深度的有效像素按内参换算为三维坐标。PC 可以旋转点云查看几何轮廓，取得设备外参且有时间差在 50 毫秒内的彩色帧时，还可以给点云着色。板端算法可直接订阅 `/camera/chassis_oak_d_pro/depth/color/points` 获取以米为单位的 XYZ。

[![OAK-D Pro AF 的 PC 三维点云页](../assets/ui/current/oak-cloud.webp)](../assets/ui/current/oak-cloud.webp)

底盘识别算法若要给 RGB 像素取深度，可订阅 `aligned_depth_to_color/image_raw`。其 640 × 360 深度图与彩色图使用相同的像素坐标，`16UC1` 像素值表示毫米，0 表示该像素无有效深度。[对齐深度界面](../assets/ui/current/oak-aligned.webp)

## 预览、调试与板端采集

相机页可查看图像、深度与标定、实时话题、参数和日志，页签随设备能力变化。惯导页展示 ESKF 姿态和曲线，雷达页支持旋转点云、俯视、按反射强度或高度着色。诊断页检查数据新鲜度和连接状态。PC 关闭预览后，七个板端采集服务继续向其他订阅者发布。[完整界面图册](../README.md#实机界面图册) · [板端服务与设备绑定](S600_BOARD_API.md)

### N300 姿态与 MID360 点云

N300 页面按时间显示角速度、加速度和去重力加速度，可同时检查姿态参考与初始化状态。MID360 页面显示三维点云和雷达内置 IMU。本组两张图于 01:37:53 和 01:37:55 在正式 600 秒窗口结束后单独采集。[N300 的 10 个设备话题](sensors/n300_pro/README.md) · [MID360 的字段与逐点时间](sensors/mid360/README.md)

| N300 PRO | MID360 |
|---|---|
| [![N300 独立惯导的姿态与曲线](../assets/ui/20261203-stress/pc-n300.webp)](../assets/ui/20261203-stress/pc-n300.webp) | [![Livox MID360 的工作台点云](../assets/ui/20261203-stress/pc-mid360.webp)](../assets/ui/20261203-stress/pc-mid360.webp) |

### 打开工作台并接入板端算法

在已经配置好板端 SSH 登录的 Linux PC 上，进入仓库后运行 `./启动S600传感器工作台.sh`。在 S600 终端中执行 `cd ~/s600_sensors` 和 `source s600_sensors/env.sh`，再运行相应设备 README 中的 Python 或 ROS 2 示例。图像、惯导、雷达原始流由各自服务独立采集；参数、日志、录制和维护入口见[板端调用手册](S600_BOARD_API.md)。

## 实机负载与连续性

### 2026-12-03 · 七设备 600 秒压力测试

板端 30 路接收 **1,934,334 条消息**，七项采集服务持续运行。整机 CPU 平均 **60.7%**、采样峰值 **69.8%**，内存峰值 **7.73 GiB**，最高温度 **52.0 °C**。严格连续性验收在板端和 PC 均未通过：MID360 内置 IMU 有两次接收停顿、驱动队列丢弃计数增加 320，OAK 彩色序号缺口增加 4。PC 的 N300 与 MID360 共享预览出现一次 0.615 秒积压，随后恢复；五相机预览未重连。[分设备实收率、阈值、逐流 CSV 与完整报告](validation/2026-12-03.md)

[![压测期间的 CPU、内存和温度曲线](../assets/ui/20261203-stress/s600-resources.png)](validation/2026-12-03.md)

**USB 3 实测 · 2026-12-02 23:16**　当天稍早的一次连接协商为 USB SUPER（USB 3）。在这个档位下，彩色目标为 60 fps，深度和双目灰度目标为 30 fps。下表记录 S600 连续订阅 `/camera/chassis_oak_d_pro/` 15 秒的实际接收频率，九路均未触发停顿阈值。上方底盘截图采自随后协商为 USB HIGH 的连接。

| 底盘话题 | 板端实收 |
| --- | --- |
| 彩色图像 | 60.01 Hz |
| 原生深度、左目灰度、右目灰度 | 各 30.01 Hz |
| 对齐彩色的深度、XYZ 点云 | 30.00 Hz、30.01 Hz |
| 陀螺仪、加速度计、合并 IMU | 各约 101.08 Hz |

当晚另一次七设备 PC 检查中，底盘页面收到彩色、原生深度和左右灰度帧，其余四台相机的概览、N300 和 MID360 同时有新数据。板端深度图为 640 × 400、`16UC1`，坐标系为 `chassis_oak_d_pro_depth_optical_frame`。[板端复现命令](../oak_camera/README.md)

<details>
<summary>换机前的历史负载与长测 · 2026-12-01</summary>

当天头部和底盘均使用 D457。七台设备同时工作，板端订阅 30 路 ROS 数据，PC 打开全部预览流。D457 彩色配置为 640 × 480、60 Hz，三台 RealSense 深度为 640 × 480、30 Hz，两台腕部相机为 1280 × 720、60 Hz。下表的 CPU 百分比以 S600 整机 18 核合计为 100%。[查看当时的实机图册](HISTORICAL_UI.md)

| 观测 | 实测结果 |
| --- | --- |
| 仅运行采集服务 | 30 秒内平均 CPU **17.9%**。 |
| 板端全流订阅 + PC 全流预览 | 前、后两段各 60 秒，平均 CPU 分别为 **63.8%** 和 **63.6%**。上一版相同采集档位下为 67.8% 和 67.9%。 |
| 板端连续性 | **600 秒通过**。共接收 2,052,077 条消息，各流均在停顿阈值内，未检测到时间戳倒退或采集服务重启。 |
| PC 显示连续性 | **700 秒严格验收未通过**。IMU / 雷达视图两次超过 0.6 秒新鲜度阈值，随后自行恢复。全部预览流中最大的接收间隔为 1.30 秒。 |

板端停顿阈值按数据流设置为 0.1 或 0.5 秒。该检查验证接收连续性，逐帧完整性需要另行核对设备帧号。这里的 1.30 秒是相邻预览更新的最大间隔，端到端延迟需要单独测量。

</details>

[返回工程 README，查看启动命令和板端接口](../README.md)
