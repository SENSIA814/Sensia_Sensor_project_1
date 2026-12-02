# SENSIA · S600 传感器工作台

底盘 **Luxonis OAK-D Pro AF** 通过 DepthAI 接入 S600，与头部 RealSense、胸部 D430、左右腕相机、N300 PRO 惯导和 Livox MID360 雷达一起采集。PC 工作台通过 SSH 预览和调试，板端算法通过 Python 或 ROS 2 直接读取数据。

[实机界面图册](#实机界面图册) · [首次打开工作台](#首次打开工作台) · [板端 Python 与 ROS 2](#python-与-ros-2-接口) · [部署与设备绑定](#部署与设备绑定) · [七设备总览](#七设备总览) · [项目展示页](docs/SHOWCASE.md)

## 七个传感器的接口

| 设备及独立 README | 可调用的数据与功能 |
|---|---|
| [头部 RealSense（SDK D455）](docs/sensors/head_d457/README.md) | USB 3，本次 RGB 640×480 @ 60 Hz，深度和两路红外 640×480 @ 30 Hz；彩色点云、对齐深度及运动流。 |
| [胸部 D430](docs/sensors/chest_d430/README.md) | 640×480 @ 30 Hz 深度和左右红外；无纹理 XYZ 点云。 |
| [底盘 OAK-D Pro AF](docs/sensors/chassis_oak_d_pro/README.md) | USB 3，本次彩色 640×360 @ 60 Hz、深度与双目灰度 640×400 @ 30 Hz；彩色对齐深度、XYZ 和 BMI270。 |
| [左腕 RGB](docs/sensors/left_wrist_rgb/README.md) | 左腕 USB 端口，1280×720 @ 60 Hz MJPEG、按需解码的 RGB 和 V4L2 控制。 |
| [右腕 RGB](docs/sensors/right_wrist_rgb/README.md) | 右腕独立 USB 端口、图像话题和曝光控制；与左腕可同时采集。 |
| [N300 PRO](docs/sensors/n300_pro/README.md) | 500 Hz 惯性测量与 ESKF 姿态、磁场、温度、气压、HI91 帧和滤波诊断。 |
| [Livox MID360](docs/sensors/mid360/README.md) | 约 10 Hz 三维激光点云、逐点时间、反射强度、标签和约 200 Hz 的雷达 IMU。 |

[全部 ROS 2 话题、类型与 QoS](docs/sensors/ROS2_TOPICS.md) · [Python 公共调用与运行环境](docs/sensors/README.md) · [七设备 600 秒实测及素材](docs/validation/2026-12-03.md)

## 实机界面图册

### 底盘 OAK-D Pro AF

**画面总览**　左上为 RGB，右上为原生深度，下排是校正后的左右目灰度。本次底盘截图时，S600 与 OAK 协商为 USB 2.0 High-Speed（`HIGH`，480 Mbit/s），RGB（640×360）、深度及左右目灰度（640×400）的生效档位均为 **10 fps**。把指针移到深度图上可读取距离。公开截图已遮蔽设备标识并降低现场画面细节。

[![底盘 OAK-D Pro AF 的画面总览，显示 RGB、原生深度和校正左右目灰度](assets/ui/current/oak-images.webp)](assets/ui/current/oak-images.webp)

**板端调用**　相机别名为 `chassis_oak_d_pro`，Python 客户端为 `oak_camera.client`，ROS 2 话题前缀为 `/camera/chassis_oak_d_pro/`。本车保存的启动目标为 RGB **60 fps**、深度及左右目灰度 **30 fps**。此前在 USB 3 SuperSpeed（`SUPER`）链路上单独订阅 15 秒，RGB 实收 **60.01 fps**、原生深度 **30.01 fps**，九路订阅的接收停顿计数均为 0。[S600 读取指令](#python-与-ros-2-接口) · [采样范围与实测结果](docs/SHOWCASE.md#实机负载与连续性)

<details>
<summary>查看底盘 OAK 的点云、对齐深度和 IMU</summary>

**3D 点云**　拖动旋转视角，滚轮缩放。PC 将深度图按内参投影到右目校正光学坐标系。取得匹配的彩色帧和外参时，PC 可为预览点云着色。板端 `depth/color/points` 话题提供以米为单位的 XYZ。

[![底盘 OAK-D Pro AF 的三维点云预览](assets/ui/current/oak-cloud.webp)](assets/ui/current/oak-cloud.webp)

**对齐深度**　OAK 将深度映射到 640×360 的彩色图像坐标。悬停像素可读出距离。板端从 `aligned_depth_to_color/image_raw` 读取以毫米为单位的 16 位深度。

[![底盘 OAK-D Pro AF 的彩色视角对齐深度](assets/ui/current/oak-aligned.webp)](assets/ui/current/oak-aligned.webp)

**IMU 传感器**　根据设备时间戳查看底盘相机自带 BMI270 的三轴角速度和加速度，单位分别为 rad/s 和 m/s²。车体 N300 PRO 的惯导数据在工作台另有独立页面。

[![底盘 OAK-D Pro AF 板载 BMI270 的陀螺仪与加速度曲线](assets/ui/current/oak-imu.webp)](assets/ui/current/oak-imu.webp)

</details>

<details>
<summary>查看底盘 OAK 的设备信息、参数和日志</summary>

**设备与全部信息**　用下拉菜单查看采集状态、CameraInfo 与诊断，也可以切换到 DepthAI 设备能力或 ROS 2 话题接收状态。这张截图中的设备清单保留了登记时的 `SUPER`，左侧实时状态显示拍图时实际协商的 `USB HIGH`。

[![底盘 OAK-D Pro AF 的设备与采集信息页](assets/ui/current/oak-info.webp)](assets/ui/current/oak-info.webp)

**参数调试**　搜索 `fps` 可核对当前采集档位。MXID 和采集帧率在运行中只读。要修改帧率，在板端配置文件中设置 `rgb_fps`（RGB）和 `fps`（深度与左右目），然后重启底盘服务。[OAK 启动配置](oak_camera/README.md#启动配置)

[![底盘 OAK-D Pro AF 的 ROS 2 参数页](assets/ui/current/oak-parameters.webp)](assets/ui/current/oak-parameters.webp)

**运行日志**　按时间查看本次预览的连接事件、驱动消息和操作回执。在板端可用 `journalctl -u oak-camera@chassis_oak_d_pro.service` 查看采集服务日志。

[![底盘 OAK-D Pro AF 的工作台运行日志](assets/ui/current/oak-logs.webp)](assets/ui/current/oak-logs.webp)

</details>

### 七设备总览

下图采自 12 月 3 日的压力测试，七台设备都有实时预览。在「全部传感器」中可查看五台相机、N300 PRO 和 MID360 的预览。选择设备卡片即可进入对应的图像、点云或姿态页面。关闭 PC 预览后，S600 上的采集服务继续运行。

[![换装后的七设备总览，底盘卡片对应 OAK-D Pro AF](assets/ui/20261203-stress/pc-overview.webp)](assets/ui/20261203-stress/pc-overview.webp)

### 头部 RealSense

下图保留 12 月 2 日 23:16 的头部卡片，可与上方 12 月 3 日的 USB 3 实测总览比较。当时的头部相机是从原底盘移来的 RealSense，SDK 枚举为 D455，别名为 `head_d457`。该头部相机的 USB 2 档位启用彩色 424×240、深度和左红外 480×270，三路均为 15 fps。右红外通道在此档位关闭。

[![23:16 七设备总览中的头部 RealSense D455 卡片](assets/ui/current/head-images.webp)](assets/ui/current/head-images.webp)

当前各设备的板端数据和配置见[七设备接口手册](docs/S600_BOARD_API.md)。换装前的 31 个界面已单独存档，可按设备查找。[历史图册](docs/HISTORICAL_UI.md) · [N300、MID360 与诊断](docs/HISTORICAL_UI.md#全部传感器与诊断) · [胸部 D430](docs/HISTORICAL_UI.md#胸部-d430) · [左腕 RGB](docs/HISTORICAL_UI.md#左腕-rgb) · [右腕 RGB](docs/HISTORICAL_UI.md#右腕-rgb)

## 首次打开工作台

以下步骤适用于已部署采集服务的 S600 和 Ubuntu 桌面 PC。先在 PC 终端安装界面依赖、下载项目，再连接自己的板卡。

```bash
sudo apt install git openssh-client python3-numpy python3-pyqt5 python3-opencv python3-yaml
git clone https://github.com/SENSIA814/Sensia_Sensor_project_1.git
cd Sensia_Sensor_project_1
read -rp 'S600 地址或主机名：' S600_HOST
read -rp 'S600 登录账户：' S600_USER
ssh "$S600_USER@$S600_HOST" hostname
```

首次登录时核对主机指纹。工作台使用 OpenSSH 批处理模式。可使用自己的 SSH 密钥，或使用已在 OpenSSH 配置中为该主机启用的连接复用。先验证非交互方式可以读到主机名，再启动工作台。

```bash
ssh -o BatchMode=yes "$S600_USER@$S600_HOST" hostname
./启动S600传感器工作台.sh --host "$S600_HOST" --user "$S600_USER"
```

在「全部传感器」中确认已接入的设备在线。底盘卡片应显示 OAK 型号和 MXID，进入「画面总览」可看彩色、原生深度和校正左右目。头部相机按 USB 链路的实际可用流显示。打开 MID360 可旋转点云、按反射强度着色。关闭 PC 窗口后，板端服务继续采集。首次希望启用 H.264/H.265 预览时，在 PC 的仓库目录构建一次解码器，然后重新打开工作台。

```bash
sudo apt install g++ pkg-config libavcodec-dev libavutil-dev libswscale-dev
bash d457_camera/native/build_pc_decoder.sh
```

要从 PC 留存一次连接检查，可在仓库目录运行以下命令。验证器打开底盘画面页，检查当前档位启用的图像、其余相机的概览与两台传感器，并在输出目录保存截图和 `result.json`。结果反映采样时刻各路数据的新鲜度。

```bash
/usr/bin/python3 -m tools.verify_s600_sensor_gui --host "$S600_HOST" --user "$S600_USER" \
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
| 头部 RealSense · `/camera/head_d457/color/image_raw` | `sensor_msgs/msg/Image`，RGB8 | 12 月 3 日 USB 3 档位为彩色 640×480 @ 60 Hz、深度和左右红外 640×480 @ 30 Hz；12 月 2 日 USB 2 总览卡片显示此前的 15 Hz 档位 |
| 底盘 OAK-D Pro AF · `/camera/chassis_oak_d_pro/color/image_raw` | `sensor_msgs/msg/Image`，RGB8 | 彩色和对齐深度 640×360，原生深度与双目灰度 640×400。保存目标为 RGB 60 Hz、深度和灰度 30 Hz。截图时 USB `HIGH` 的实际档位为 10/10 Hz。用 `ros2 param get /camera/chassis_oak_d_pro rgb_fps` 查询当前生效的彩色档位 |
| 胸部 D430 · `/camera/chest_d430/depth/image_rect_raw` | `sensor_msgs/msg/Image`，16UC1，毫米 | 深度和双红外 640×480 @ 30 Hz |
| 两台腕部 RGB · `/camera/left_wrist_rgb/color/image_raw` | `sensor_msgs/msg/Image` | 相机采集 MJPEG 1280×720 @ 60 Hz，原图按订阅解码 |
| N300 PRO · `/n300/imu_raw`、`/n300/imu` | `sensor_msgs/msg/Imu`，原始测量与 ESKF 姿态 | 500 Hz，姿态使用启动时的相对航向 |
| MID360 · `/mid360/points`、`/mid360/imu` | `sensor_msgs/msg/PointCloud2`、`sensor_msgs/msg/Imu` | 点云约 10 Hz，雷达内置 IMU 约 200 Hz |

在同一个板端环境中运行下面的 Python 示例。它只为底盘 OAK 订阅深度，等待三种设备各有一份新数据后，打印深度图尺寸、Z 轴角速度和一帧雷达点数。

```python
from time import monotonic
from s600_sensors.client import SensorSuite

depth_topic = 'depth/image_rect_raw'
with SensorSuite(cameras=('chassis_oak_d_pro',), camera_streams=(depth_topic,)) as sensors:
    camera = sensors.cameras['chassis_oak_d_pro']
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

部署器为板端部署账户建立统一的板端入口 `~/s600_sensors`，指向现有部署目录 `~/d457_driver`，其中包含 ROS 2 Jazzy 的项目环境。给已适配板卡更新源码时，在 **PC 仓库根目录**运行以下命令。

```bash
/usr/bin/python3 -m tools.deploy_s600_sensors --host "$S600_HOST" --user "$S600_USER" \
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

12 月 3 日七设备压力测试中，S600 在 600 秒内收到 1,934,334 条消息，整机 CPU 平均 60.7%。板端记录了 MID360 IMU 两次接收停顿及 OAK 彩色源序号缺口，PC 记录一次共享预览积压。七项采集服务均持续运行。[本次结果与逐流数据](docs/validation/2026-12-03.md)

![五台相机、N300 PRO 和 MID360 接入 S600。板端通过 ROS 2 向算法提供原始数据，PC 通过 SSH 获取远程预览。](assets/readme/dataflow.svg)

RealSense 可以在采集进程内交付预览帧。OAK 使用独立的 DepthAI 采集服务，PC 根据无损 16 位深度与对应内参生成预览点云。底盘提供深度到彩色的外参时，PC 可用时间戳相差不超过 50 ms 的彩色预览帧为点云着色。底盘板端算法可直接订阅 `/camera/chassis_oak_d_pro/depth/color/points` 取得米制 XYZ。腕部预览可直通 MJPEG，彩色预览的实际编码器可在信息页的 ROS 2 接收状态中查看。

**历史配置（底盘 D457）**　在五相机、IMU、雷达全流订阅与 PC 预览同时运行的两段 60 秒测量中，S600 整机 CPU 平均占用由上一版的 **67.8% 左右降至 63.6%–63.8%**。仅开启板端采集时约 **17.9%**。这些数值以全部 18 核合计为 100%。远程预览会按带宽调整刷新率，板端算法读取原始话题时可得到对应采集档位的数据。[实测条件与显示延迟](docs/SHOWCASE.md)
