# SENSIA · S600 传感器工作台

在一台 S600 上采集五台相机、N300 PRO 惯导和 Livox MID360 雷达。机器人上的算法可以用 Python 或 ROS 2 直接读取原始数据，开发者可以在 Linux PC 上通过 SSH 查看图像、点云和姿态，检查设备参数与采集状态。

[项目展示页](docs/SHOWCASE.md) · [首次打开工作台](#首次打开工作台) · [Python 与 ROS 2 接口](#python-与-ros-2-接口) · [部署与设备绑定](#部署与设备绑定)

![五台相机、N300 PRO 和 MID360 接入 S600。板端通过 ROS 2 向算法提供原始数据，PC 通过 SSH 获取远程预览。](assets/readme/dataflow.svg)

**实机记录**　七台设备同时采集、PC 打开全部预览时，板端在 10 分钟内从 30 路原始 ROS 流收到 2,052,077 条消息，未检测到超阈值停顿或采集服务重启。PC 在 700 秒内出现两次数据过期提示，随后自行恢复。设备档位、CPU 对照及验收边界见[项目展示页](docs/SHOWCASE.md)。

## 首次打开工作台

以下步骤适用于已部署采集服务的 S600 和 Ubuntu 桌面 PC。先在 PC 终端安装界面依赖、下载项目，再连接自己的板卡。

```bash
sudo apt install git openssh-client python3-numpy python3-pyqt5 python3-opencv python3-yaml
git clone https://github.com/SENSIA814/Sensia_Sensor_project_1.git
cd Sensia_Sensor_project_1
read -rp 'S600 地址或主机名：' S600_HOST
ssh "sunrise@$S600_HOST" hostname
```

首次连接时核对主机指纹。上位机使用 OpenSSH 批处理模式，下面第一条命令应能直接返回主机名。若出现 `Permission denied`，先为 `sunrise` 配好 SSH 密钥或可复用的 SSH 会话，再运行启动器。

```bash
ssh -o BatchMode=yes "sunrise@$S600_HOST" hostname
./启动S600传感器工作台.sh --host "$S600_HOST" --user sunrise
```

在「全部传感器」中确认已接入的设备在线。打开头部相机可查看 RGB、深度与双红外，打开 MID360 可旋转点云、按反射强度着色。关闭 PC 窗口后，板端服务继续采集。首次希望启用 H.264/H.265 预览时，在 PC 的仓库目录构建一次解码器，然后重新打开工作台。

```bash
sudo apt install g++ pkg-config libavcodec-dev libavutil-dev libswscale-dev
bash d457_camera/native/build_pc_decoder.sh
```

## Python 与 ROS 2 接口

在 **S600 终端**加载板端 ROS 2 Jazzy 环境。以下命令先读取一条原始惯导消息，然后测量雷达点云接收频率。按 `Ctrl+C` 结束测量。

```bash
cd /home/sunrise/d457_driver
source d457_camera/env.sh
ros2 topic echo /n300/imu_raw --once --qos-reliability best_effort
ros2 topic hz /mid360/points
```

| 设备与典型话题 | 消息或数据 | 本项目采集配置 |
| --- | --- | --- |
| 头部、底盘 D457 · `/camera/head_d457/color/image_raw` | `sensor_msgs/msg/Image`，RGB8 | 彩色 640×480 @ 60 Hz，深度和双红外 640×480 @ 30 Hz |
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

现有板端布局使用 `sunrise` 账户、`/home/sunrise/d457_driver` 和 ROS 2 Jazzy。给已适配板卡更新源码时，在 **PC 仓库根目录**运行：

```bash
/usr/bin/python3 -m tools.deploy_s600_sensors --host "$S600_HOST" --user sunrise \
  --build-preview --build-eskf --build-receiver --build-video
```

部署器先备份旧源码，上传后核对 SHA-256，再编译相机预览组件、ESKF 和硬件编码助手。新板还需要与镜像匹配的 RealSense SDK、Python 绑定、内核驱动及 S600 多媒体 SDK。安装 N300 和 MID360 服务用 `--install`，相机另按下表登记和安装。

| 在自己的机器人上配置 | 操作入口 |
| --- | --- |
| 三台 RealSense 的安装位置 | 按实际序列号匹配头部、胸部和底盘，检查板端 `realsense_config/cameras.json` 中的别名与命名空间。[多相机集成](realsense_multi/README.md) |
| 两台腕部相机 | 用 `/dev/v4l/by-path/` 下的物理 USB 端口分别登记左右腕。[腕部登记与配置](realsense_multi/README.md) |
| N300 PRO | 核对串口路径，静置完成姿态初始化。[惯导驱动](n300_imu/README.md) |
| Livox MID360 | 核对板端雷达网口地址、雷达地址与端口。[雷达驱动](mid360_lidar/README.md) |

## 预览与性能

三台 RealSense 在各自的 ROS 2 组件进程内交付预览帧。PC 根据无损 16 位深度和标定参数计算显示点云，板端算法可直接订阅原始 `PointCloud2`。自动模式下，两台 D457 的 RGB 预览由 S600 VPU 编为 H.264，腕部沿用相机的 MJPEG，深度使用无损 PNG。

在五相机、IMU、雷达全流订阅与 PC 预览同时运行的两段 60 秒测量中，S600 整机 CPU 平均占用由上一版的 **67.8% 左右降至 63.6%–63.8%**。仅开启板端采集时约 **17.9%**。这些数值以全部 18 核合计为 100%。远程预览会按带宽调整刷新率，板端算法读取原始话题时可得到对应采集档位的数据。[实测条件与显示延迟](docs/SHOWCASE.md)
