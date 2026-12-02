# SENSIA · S600 传感器工作台

在一台 S600 上采集五台相机、N300 PRO 惯导和 Livox MID360 雷达。机器人上的算法可以用 Python 或 ROS 2 直接读取原始数据，开发者可以在 Linux PC 上通过 SSH 查看图像、点云和姿态，检查设备参数与采集状态。

[S600 板端调用手册](docs/S600_BOARD_API.md) · [实机界面图册](#实机界面图册) · [项目展示页](docs/SHOWCASE.md) · [首次打开工作台](#首次打开工作台) · [Python 与 ROS 2 接口](#python-与-ros-2-接口) · [部署与设备绑定](#部署与设备绑定)

![五台相机、N300 PRO 和 MID360 接入 S600。板端通过 ROS 2 向算法提供原始数据，PC 通过 SSH 获取远程预览。](assets/readme/dataflow.svg)

**当前硬件**　底盘使用 Luxonis OAK-D Pro AF，Python 客户端为 `oak_camera.client`，ROS 2 话题前缀为 `/camera/chassis_oak_d_pro/`。头部使用从原底盘移来的 RealSense（序列号尾号 0386，SDK 型号 D455），话题前缀为 `/camera/head_d457/`。[底盘 Python 和 ROS 2 读取示例](#python-与-ros-2-接口)

**换装后实测（2026-12-02）**　S600 连续订阅底盘 OAK 15 秒，RGB 实收 **60.01 fps**，原生深度 **30.01 fps**，九路订阅均未触发停顿阈值。PC 端通过新名称收到了底盘四路图像，同次检查中其余四台相机、N300 和 MID360 均有新数据。[实测档位、采样范围与历史负载](docs/SHOWCASE.md#实机负载与连续性)

## 实机界面图册

[全部传感器与诊断](#全部传感器与诊断) · [原头部 D457](#头部-d457) · [胸部 D430](#胸部-d430) · [原底盘 D457](#底盘-d457) · [左腕 RGB](#左腕-rgb) · [右腕 RGB](#右腕-rgb)

**以下图册全部为更换相机之前的历史截图。** 2026 年 12 月 1 日在 S600 实机上逐页采集了 31 个可操作页面，以及 5 个视角和下拉选项的截图。公开图降低了 RGB、红外画面和现场几何的细节，设备标识及诊断文本已脱敏或节选。展开设备分组可按页签顺序浏览，点击截图可打开原尺寸大图。相机侧栏的「断开远程预览」只关闭当前预览连接，「停止此相机」会停止这台设备的板端采集。

### 全部传感器与诊断

**全部传感器（历史截图）**　从七张设备卡片检查在线状态、画面和更新频率。点击卡片下方的按钮进入该设备。

[![全部传感器](assets/ui/overview.webp)](assets/ui/overview.webp)

<details>
<summary>历史截图 · 展开 N300 PRO、MID360 和诊断页</summary>

**N300 PRO · IMU**　对照姿态视图和四组曲线，读出角速度、含重力加速度及去重力加速度。静置初始化会重置板端相对航向。「显示话题频率」控制供预览使用的数据发布频率。

[![N300 PRO · IMU](assets/ui/n300.webp)](assets/ui/n300.webp)

**MID360 · 三维视角**　拖动查看点云与遮挡，滚轮缩放。可按高度、反射强度或距离着色，画面下方显示雷达内置 IMU 读数。

[![MID360 · 三维视角](assets/ui/mid360.webp)](assets/ui/mid360.webp)

**MID360 · 俯视**　同一雷达页切换到俯视，可以观察扫描覆盖范围。暂停画面后仍可调整视角。需要留样时，用「保存点云 / IMU 快照」导出当前预览点和状态。

[![MID360 · 俯视](assets/ui/mid360-top.webp)](assets/ui/mid360-top.webp)

**IMU / 雷达诊断**　联看 ROS 话题速率、时间、队列与校验状态。设备页的「查看服务」和「读取日志」会在这里留下回执。

[![IMU / 雷达诊断](assets/ui/diagnostics.webp)](assets/ui/diagnostics.webp)

</details>

### 头部 D457

<details>
<summary>历史截图 · 展开头部 D457 的 7 个页签及信息下拉视图</summary>

**头部 D457 · 画面总览**　并排查看 RGB、深度、左红外和右红外。鼠标悬停在深度图上可读取该像素的距离。

[![头部 D457 · 画面总览](assets/ui/head_d457-images.webp)](assets/ui/head_d457-images.webp)

**头部 D457 · 3D 点云**　左键旋转、右键平移、滚轮缩放，双击恢复视角。侧栏可将当前预览点云保存为 PLY。

[![头部 D457 · 3D 点云](assets/ui/head_d457-cloud.webp)](assets/ui/head_d457-cloud.webp)

**头部 D457 · 对齐深度**　观察映射到彩色相机视角的深度图。用侧栏色阶上限调整显示，再悬停读取距离。

[![头部 D457 · 对齐深度](assets/ui/head_d457-aligned.webp)](assets/ui/head_d457-aligned.webp)

**头部 D457 · IMU 传感器**　分别查看相机陀螺仪和加速度计的三轴曲线，单位为 rad/s 和 m/s²。

[![头部 D457 · IMU 传感器](assets/ui/head_d457-imu.webp)](assets/ui/head_d457-imu.webp)

**头部 D457 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![头部 D457 · 设备与全部信息 · 实时状态](assets/ui/head_d457-info.webp)](assets/ui/head_d457-info.webp)

**头部 D457 · 设备与全部信息 · SDK 能力**　在同一页切换到 SDK 能力，查看启动前读取的传感器选项与支持档位。

[![头部 D457 · 设备与全部信息 · SDK 能力](assets/ui/head_d457-info-sdk.webp)](assets/ui/head_d457-info-sdk.webp)

**头部 D457 · 设备与全部信息 · ROS 2 Topics**　从下拉框查看话题类型、接收频率和预览状态，用于检查当前页面正在接收哪些数据。

[![头部 D457 · 设备与全部信息 · ROS 2 Topics](assets/ui/head_d457-info-topics.webp)](assets/ui/head_d457-info-topics.webp)

**头部 D457 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![头部 D457 · 参数调试](assets/ui/head_d457-parameters.webp)](assets/ui/head_d457-parameters.webp)

**头部 D457 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![头部 D457 · 运行日志](assets/ui/head_d457-logs.webp)](assets/ui/head_d457-logs.webp)

</details>

### 胸部 D430

<details>
<summary>历史截图 · 展开胸部 D430 的 5 个页签</summary>

**胸部 D430 · 画面总览**　对照深度与左右红外，在深度图上悬停可读出对应像素的距离。胸部模组提供深度和红外通道。

[![胸部 D430 · 画面总览](assets/ui/chest_d430-images.webp)](assets/ui/chest_d430-images.webp)

**胸部 D430 · 3D 点云**　旋转或平移纯深度点云以查看视野和空洞，使用侧栏的快照按钮可导出预览 PLY。

[![胸部 D430 · 3D 点云](assets/ui/chest_d430-cloud.webp)](assets/ui/chest_d430-cloud.webp)

**胸部 D430 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![胸部 D430 · 设备与全部信息 · 实时状态](assets/ui/chest_d430-info.webp)](assets/ui/chest_d430-info.webp)

**胸部 D430 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![胸部 D430 · 参数调试](assets/ui/chest_d430-parameters.webp)](assets/ui/chest_d430-parameters.webp)

**胸部 D430 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![胸部 D430 · 运行日志](assets/ui/chest_d430-logs.webp)](assets/ui/chest_d430-logs.webp)

</details>

### 底盘 D457

<details>
<summary>历史截图 · 展开底盘 D457 的 7 个页签</summary>

**底盘 D457 · 画面总览**　并排查看 RGB、深度、左红外和右红外。鼠标悬停在深度图上可读取该像素的距离。

[![底盘 D457 · 画面总览](assets/ui/chassis_d457-images.webp)](assets/ui/chassis_d457-images.webp)

**底盘 D457 · 3D 点云**　左键旋转、右键平移、滚轮缩放，双击恢复视角。侧栏可将当前预览点云保存为 PLY。

[![底盘 D457 · 3D 点云](assets/ui/chassis_d457-cloud.webp)](assets/ui/chassis_d457-cloud.webp)

**底盘 D457 · 对齐深度**　观察映射到彩色相机视角的深度图。用侧栏色阶上限调整显示，再悬停读取距离。

[![底盘 D457 · 对齐深度](assets/ui/chassis_d457-aligned.webp)](assets/ui/chassis_d457-aligned.webp)

**底盘 D457 · IMU 传感器**　分别查看相机陀螺仪和加速度计的三轴曲线，单位为 rad/s 和 m/s²。

[![底盘 D457 · IMU 传感器](assets/ui/chassis_d457-imu.webp)](assets/ui/chassis_d457-imu.webp)

**底盘 D457 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![底盘 D457 · 设备与全部信息 · 实时状态](assets/ui/chassis_d457-info.webp)](assets/ui/chassis_d457-info.webp)

**底盘 D457 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![底盘 D457 · 参数调试](assets/ui/chassis_d457-parameters.webp)](assets/ui/chassis_d457-parameters.webp)

**底盘 D457 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![底盘 D457 · 运行日志](assets/ui/chassis_d457-logs.webp)](assets/ui/chassis_d457-logs.webp)

</details>

### 左腕 RGB

<details>
<summary>历史截图 · 展开左腕 RGB 的 4 个页签及信息下拉视图</summary>

**左腕 RGB · 画面总览**　检查腕部彩色画面、帧率与连接状态。侧栏可保存 RGB 快照或单独复位这台 USB 相机。

[![左腕 RGB · 画面总览](assets/ui/left_wrist_rgb-images.webp)](assets/ui/left_wrist_rgb-images.webp)

**左腕 RGB · 设备与全部信息 · 实时状态**　查看帧率、USB 状态、V4L2 控制值及 CameraInfo。

[![左腕 RGB · 设备与全部信息 · 实时状态](assets/ui/left_wrist_rgb-info.webp)](assets/ui/left_wrist_rgb-info.webp)

**左腕 RGB · 设备与全部信息 · UVC 能力**　从下拉框查看 UVC 支持的采集档位，可对照驱动报告的实际档位。

[![左腕 RGB · 设备与全部信息 · UVC 能力](assets/ui/left_wrist_rgb-info-sdk.webp)](assets/ui/left_wrist_rgb-info-sdk.webp)

**左腕 RGB · 设备与全部信息 · ROS 2 Topics**　从下拉框查看话题类型、接收频率和预览状态，用于检查当前页面正在接收哪些数据。

[![左腕 RGB · 设备与全部信息 · ROS 2 Topics](assets/ui/left_wrist_rgb-info-topics.webp)](assets/ui/left_wrist_rgb-info-topics.webp)

**左腕 RGB · 参数调试**　按名称搜索曝光、白平衡等控制项，查看说明与范围。「保存为启动参数」决定下次启动是否沿用。

[![左腕 RGB · 参数调试](assets/ui/left_wrist_rgb-parameters.webp)](assets/ui/left_wrist_rgb-parameters.webp)

**左腕 RGB · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![左腕 RGB · 运行日志](assets/ui/left_wrist_rgb-logs.webp)](assets/ui/left_wrist_rgb-logs.webp)

</details>

### 右腕 RGB

<details>
<summary>历史截图 · 展开右腕 RGB 的 4 个页签</summary>

**右腕 RGB · 画面总览**　检查腕部彩色画面、帧率与连接状态。侧栏可保存 RGB 快照或单独复位这台 USB 相机。

[![右腕 RGB · 画面总览](assets/ui/right_wrist_rgb-images.webp)](assets/ui/right_wrist_rgb-images.webp)

**右腕 RGB · 设备与全部信息 · 实时状态**　查看帧率、USB 状态、V4L2 控制值及 CameraInfo。

[![右腕 RGB · 设备与全部信息 · 实时状态](assets/ui/right_wrist_rgb-info.webp)](assets/ui/right_wrist_rgb-info.webp)

**右腕 RGB · 参数调试**　按名称搜索曝光、白平衡等控制项，查看说明与范围。「保存为启动参数」决定下次启动是否沿用。

[![右腕 RGB · 参数调试](assets/ui/right_wrist_rgb-parameters.webp)](assets/ui/right_wrist_rgb-parameters.webp)

**右腕 RGB · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![右腕 RGB · 运行日志](assets/ui/right_wrist_rgb-logs.webp)](assets/ui/right_wrist_rgb-logs.webp)

</details>

## 首次打开工作台

以下步骤适用于已部署采集服务的 S600 和 Ubuntu 桌面 PC。先在 PC 终端安装界面依赖、下载项目，再连接自己的板卡。

```bash
sudo apt install git openssh-client python3-numpy python3-pyqt5 python3-opencv python3-yaml
git clone https://github.com/SENSIA814/Sensia_Sensor_project_1.git
cd Sensia_Sensor_project_1
read -rp 'S600 地址或主机名：' S600_HOST
ssh "sunrise@$S600_HOST" hostname
```

首次连接时核对主机指纹。上位机使用 OpenSSH 批处理模式，请使用已配置的 SSH 密钥或可复用的 SSH 会话。上面的命令返回主机名后，在同一个 PC 终端启动工作台。

```bash
./启动S600传感器工作台.sh --host "$S600_HOST" --user sunrise
```

在「全部传感器」中确认已接入的设备在线。底盘卡片应显示 OAK 型号和 MXID，进入「画面总览」可看彩色、原生深度和校正左右目。头部相机按 USB 链路的实际可用流显示。打开 MID360 可旋转点云、按反射强度着色。关闭 PC 窗口后，板端服务继续采集。首次希望启用 H.264/H.265 预览时，在 PC 的仓库目录构建一次解码器，然后重新打开工作台。

```bash
sudo apt install g++ pkg-config libavcodec-dev libavutil-dev libswscale-dev
bash d457_camera/native/build_pc_decoder.sh
```

要从 PC 留存一次连接检查，可在仓库目录运行以下命令。验证器打开底盘画面页，检查当前档位启用的图像、其余相机的概览与两台传感器，并在输出目录保存截图和 `result.json`。结果反映采样时刻各路数据的新鲜度。

```bash
/usr/bin/python3 -m tools.verify_s600_sensor_gui --host "$S600_HOST" --user sunrise \
  --camera chassis_oak_d_pro --seconds 30 --output /tmp/s600-gui-check
```

## Python 与 ROS 2 接口

在机器人上接入算法时，可从[板端调用手册](docs/S600_BOARD_API.md)按七台设备查找功能、运行示例、查看采集服务或检查断流。[五相机分册](docs/board/CAMERAS.md)列出了各路图像、点云、标定、曝光和设备管理接口。[惯导与雷达分册](docs/board/IMU-LIDAR.md)列出了姿态、逐点时间、话题频率、诊断和直接驱动接口。

在 **S600 终端**加载板端 ROS 2 Jazzy 环境。以下命令先用 Python 和 ROS 2 读取底盘 OAK（原生深度编码为 `16UC1`），再读取惯导并测量雷达点云频率。按 `Ctrl+C` 结束测量。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
ros2 topic echo /camera/chassis_oak_d_pro/depth/image_rect_raw sensor_msgs/msg/Image --field encoding --once --qos-reliability best_effort
ros2 topic echo /n300/imu_raw --once --qos-reliability best_effort
ros2 topic hz /mid360/points
```

| 设备与典型话题 | 消息或数据 | 本项目采集配置 |
| --- | --- | --- |
| 头部 RealSense · `/camera/head_d457/color/image_raw` | `sensor_msgs/msg/Image`，RGB8 | 当前 USB 2 档位为彩色 424×240 @ 15 Hz、深度和第一路红外 480×270 @ 15 Hz |
| 底盘 OAK-D Pro AF · `/camera/chassis_oak_d_pro/color/image_raw` | `sensor_msgs/msg/Image`，RGB8 | 彩色和对齐深度 640×360，原生深度与双目灰度 640×400。当前 USB SUPER，RGB 60 Hz，深度和双目灰度 30 Hz。用 `ros2 param get /camera/chassis_oak_d_pro rgb_fps` 查询彩色目标频率 |
| 胸部 D430 · `/camera/chest_d430/depth/image_rect_raw` | `sensor_msgs/msg/Image`，16UC1，毫米 | 深度和双红外 640×480 @ 30 Hz |
| 两台腕部 RGB · `/camera/left_wrist_rgb/color/image_raw` | `sensor_msgs/msg/Image` | 相机采集 MJPEG 1280×720 @ 60 Hz，原图按订阅解码 |
| N300 PRO · `/n300/imu_raw`、`/n300/imu` | `sensor_msgs/msg/Imu`，原始测量与 ESKF 姿态 | 500 Hz，姿态使用启动时的相对航向 |
| MID360 · `/mid360/points`、`/mid360/imu` | `sensor_msgs/msg/PointCloud2`、`sensor_msgs/msg/Imu` | 点云约 10 Hz，雷达内置 IMU 约 200 Hz |

在同一个板端环境中运行下面的 Python 示例。它只为头部相机订阅深度，等待三种设备各有一份新数据后，打印深度图尺寸、Z 轴角速度和一帧雷达点数。`head_d457` 是本项目使用的相机别名。

```python
from time import monotonic
from s600_sensors.client import SensorSuite

depth_topic = 'depth/image_rect_raw'
with SensorSuite(cameras=('head_d457',), camera_streams=(depth_topic,)) as sensors:
    camera = sensors.cameras['head_d457']
    deadline = monotonic() + 10
    while monotonic() < deadline:
        sensors.spin_once(timeout=0.02)
        if camera.fresh(depth_topic) and sensors.imu.fresh('imu_raw') and sensors.lidar.fresh('points'):
            depth_mm = camera.image(depth_topic)
            gyro = sensors.imu.latest['imu_raw'].angular_velocity
            print(depth_mm.shape, gyro.z, len(sensors.lidar.points()))
            break
    else:
        raise TimeoutError('请检查相机别名、采集服务及对应话题是否有数据')
```

这里读取的是各设备的最新样本。需要时间对齐的算法应检查消息时间戳。深度图采用毫米，相机原始点云 `/camera/<别名>/depth/color/points` 的 XYZ 采用米。N300 使用 X 向右、Y 向前、Z 向上的传感器坐标，线加速度含重力。更多字段和坐标约定见[接口手册](s600_sensors/README.md)。

## 部署与设备绑定

部署器为 `sunrise` 账户建立统一的板端入口 `~/s600_sensors`，指向现有部署目录 `~/d457_driver`，其中包含 ROS 2 Jazzy 的项目环境。给已适配板卡更新源码时，在 **PC 仓库根目录**运行以下命令。

```bash
/usr/bin/python3 -m tools.deploy_s600_sensors --host "$S600_HOST" --user sunrise \
  --build-preview --build-eskf --build-receiver --build-video
```

部署器先备份旧源码，上传后核对 SHA-256，再编译相机预览组件、ESKF 和硬件编码助手。新板还需要与镜像匹配的 RealSense SDK、Python 绑定、内核驱动及 S600 多媒体 SDK。安装 N300 和 MID360 服务用 `--install`，相机另按下表登记和安装。

| 在自己的机器人上配置 | 操作入口 |
| --- | --- |
| 头部与胸部 RealSense | 按实际序列号匹配头部与胸部，检查板端 `realsense_config/cameras.json` 中的别名与命名空间。[多相机集成](realsense_multi/README.md) |
| 底盘 OAK-D Pro AF | 按 DepthAI MXID 绑定，采集服务为 `oak-camera@chassis_oak_d_pro.service`。需要 DepthAI 2.30.x。仍以旧名称运行 OAK 的板卡可按同一 MXID 迁移到新名称。[底盘接线、更名与配置](oak_camera/README.md#在另一块已部署的-s600-上更换相机) |
| 两台腕部相机 | 用 `/dev/v4l/by-path/` 下的物理 USB 端口分别登记左右腕。[腕部登记与配置](realsense_multi/README.md) |
| N300 PRO | 核对串口路径，静置完成姿态初始化。[惯导驱动](n300_imu/README.md) |
| Livox MID360 | 核对板端雷达网口地址、雷达地址与端口。[雷达驱动](mid360_lidar/README.md) |

## 预览与性能

RealSense 可以在采集进程内交付预览帧。OAK 使用独立的 DepthAI 采集服务，PC 根据无损 16 位深度与对应内参生成预览点云。底盘提供深度到彩色的外参时，PC 可用时间戳相差不超过 50 ms 的彩色预览帧为点云着色。底盘板端算法可直接订阅 `/camera/chassis_oak_d_pro/depth/color/points` 取得米制 XYZ。腕部预览可直通 MJPEG，彩色预览的实际编码器可在信息页的 ROS 2 接收状态中查看。

**历史配置（底盘 D457）**　在五相机、IMU、雷达全流订阅与 PC 预览同时运行的两段 60 秒测量中，S600 整机 CPU 平均占用由上一版的 **67.8% 左右降至 63.6%–63.8%**。仅开启板端采集时约 **17.9%**。这些数值以全部 18 核合计为 100%。远程预览会按带宽调整刷新率，板端算法读取原始话题时可得到对应采集档位的数据。[实测条件与显示延迟](docs/SHOWCASE.md)
