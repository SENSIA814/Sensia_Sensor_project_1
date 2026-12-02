# S600 板端调用手册

机器人上的 Python 程序或 ROS 2 节点可以直接读取七台设备。S600 的七个 systemd 服务各自占用对应硬件，算法订阅本机话题，PC 工作台通过 SSH 接入同一套采集。关闭工作台后，板端程序仍可独立运行。

[五相机接口与设备管理](board/CAMERAS.md) · [N300 PRO 与 MID360 接口](board/IMU-LIDAR.md) · [PC 工作台图册](../README.md#实机界面图册)

[七份独立设备 README 与 Python 调用](sensors/README.md) · [全部 ROS 2 话题、消息类型与 QoS](sensors/ROS2_TOPICS.md)

## 按设备查功能

下表使用本机器人按安装位置配置的别名，频率为配置目标。RealSense 按序列号绑定，OAK 按 DepthAI MXID 绑定，两只腕部按 USB 物理端口区分。12 月 3 日头部 USB 3 档位启用彩色 640×480 @ 60 Hz、深度及左右红外 640×480 @ 30 Hz。此前 USB 2 档位下彩色 424×240、深度和左红外 480×270，均为 15 Hz。底盘保存目标为 RGB 60 Hz、深度与双目灰度 30 Hz。USB 3 SuperSpeed 可用该档位，USB 2 High-Speed 时本驱动将图像频率限制在 10 Hz。接收频率可用 `ros2 topic hz` 独立测量。

| 设备 | S600 端可以调用的功能 | 数据入口 |
| --- | --- | --- |
| 头部 RealSense（SDK D455） | 本次启用 RGB、深度和左右红外，可按已启用的话题读取对齐深度、点云、运动流、内外参与元数据 | `/camera/head_d457/` |
| 胸部 D430 | 深度、左右红外、几何点云、图像内参、深度到红外外参及帧元数据 | `/camera/chest_d430/` |
| 底盘 OAK-D Pro AF | RGB、双目校正灰度、原生深度、彩色对齐深度、米制 XYZ 点云、BMI270 运动流、CameraInfo、静态 TF 和运行诊断。[查询底盘数据](board/CAMERAS.md#底盘-oak-d-pro-af) | `/camera/chassis_oak_d_pro/` |
| 左腕 RGB | 1280×720 @ 60 Hz MJPEG、按需解码的 RGB8、CameraInfo、V4L2 状态与硬件控制 | `/camera/left_wrist_rgb/` |
| 右腕 RGB | 与左腕相同，可单独设置曝光、检查实际档位或恢复设备 | `/camera/right_wrist_rgb/` |
| N300 PRO | 500 Hz 原始惯性测量与 ESKF 姿态、磁场、温度、气压、HI91 原始帧、设备姿态参考、去重力加速度、偏置、滤波诊断和重新静置初始化 | `/n300/` |
| Livox MID360 | 完整点云、逐点时间、反射强度、质量标签、雷达内置 IMU、链路和时钟诊断、分批频率与零距离过滤 | `/mid360/` |

### 常用任务

| 我想做什么 | 调用方式 |
| --- | --- |
| 在独立 Python 程序里取几台设备的当前数据 | 用下方 `SensorSuite` 示例。相机按别名和流选择。 |
| 把设备接入已有 ROS 算法，或只取一条高频流 | 使用原生话题回调，或将 `CameraClient`、`N300Client`、`Mid360Client` 加入已有 executor。 |
| 查消息字段、单位、QoS、帧名或时间戳 | [相机话题与运动流](board/CAMERAS.md) · [惯导、雷达与点云布局](board/IMU-LIDAR.md) |
| 查相机标定、设备信息、可写参数、USB 绑定和单台恢复 | [五相机接口与设备管理](board/CAMERAS.md) |
| 修改 IMU 或雷达启动参数，重置相对航向，直接读取串口或 UDP 包 | [N300 PRO 与 MID360 的配置和直接驱动](board/IMU-LIDAR.md) |
| 查断流、服务重启、日志、频率与资源使用 | [服务、日志与连续性](#服务日志与连续性) |
| 录下原始 ROS 消息供回放 | [记录与回放](#记录与回放) |

## 第一次在 S600 上读取

在**已部署的 S600 终端**运行。也可以从 PC 通过 SSH 登录后执行同样的命令。每开一个新的终端都要加载环境。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
echo "$ROS_DOMAIN_ID"
ros2 topic list -t
timeout 10 ros2 topic echo /n300/imu_raw --field header.frame_id --once --qos-reliability best_effort
ros2 topic info /mid360/points --verbose
```

此部署使用 ROS 2 Jazzy，默认域为 `99`。最后两条分别确认 N300 发来了新消息、查看雷达端点与 QoS。若没有数据，先检查服务状态、ROS 域以及话题上的发布者数。应用应从与采集服务相同的用户和环境启动，以使用本机 DDS 配置和 Python 模块。

底盘 OAK 可以用专用 Python 客户端读五秒，也可以用 ROS 2 读取一帧原生深度的编码（`16UC1`）。

```bash
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
ros2 topic echo /camera/chassis_oak_d_pro/depth/image_rect_raw sensor_msgs/msg/Image --field encoding --once --qos-reliability best_effort
```

以下示例可在刚才的终端整段粘贴。只为头部相机订阅深度图，并等到惯导和雷达也收到新消息。

```bash
python3 - <<'PY'
from time import monotonic
from s600_sensors.client import SensorSuite

depth_key = "depth/image_rect_raw"
with SensorSuite(cameras=("head_d457",), camera_streams=(depth_key,)) as sensors:
    head = sensors.cameras["head_d457"]
    deadline = monotonic() + 10
    while monotonic() < deadline:
        sensors.spin_once(timeout=0.02)
        if head.fresh(depth_key) and sensors.imu.fresh("imu_raw") and sensors.lidar.fresh("points"):
            depth_mm = head.image(depth_key)
            imu = sensors.imu.latest["imu_raw"]
            cloud = sensors.lidar.points()
            print("头部深度图", depth_mm.shape, depth_mm.dtype)
            print("N300 坐标系与 Z 轴角速度", imu.header.frame_id, imu.angular_velocity.z)
            print("MID360 本帧点数与字段", len(cloud), cloud.dtype.names)
            break
    else:
        raise TimeoutError("请检查对应设备的服务、话题发布者和 ROS 域")
PY
```

更换底盘前的历史样本读到了 `(480, 640) uint16` 深度图、坐标系 `n300_link_rfu` 和含 14,080 个点的一帧 MID360 数据。点数随扫描和过滤而变。深度像素以毫米计，雷达 XYZ 以米计。上例的三份数据分别取自各自最新帧。若要融合，需使用各消息的采样时间、雷达逐点时间和已标定的安装外参。

## Python 接口速查

| 对象或接口 | 用法与返回值 |
| --- | --- |
| `SensorSuite(cameras=(), camera_streams=...)` | 创建 N300 和 MID360 订阅，默认不读取相机。可传入多个不同的相机别名，所列相机共用同一组流后缀。每台选中的相机由一个本机订阅子进程接收。 |
| `suite.spin_once(timeout)`、`suite.close()` | 在一个线程里循环调用前者以处理 IMU、雷达回调。后者释放订阅和相机子进程。使用 `with` 可自动清理。 |
| `suite.cameras[alias]` | 通过 `latest[key]` 取原消息，`image(key)` 取图像 NumPy 副本，`points(max_points=...)` 取相机点云的 XYZ 和颜色。用 `fresh(key)` 或 `sequences` 观察更新。 |
| `CameraClient(alias, streams=(... ,))` | 底盘使用 `from oak_camera.client import CameraClient`，可按 `chassis_oak_d_pro` 或本机注册的 MXID 选取。五相机通用客户端来自 `realsense_multi.client`。将节点添加到自己的 executor 或循环调用 `poll()`，可为每台相机指定不同的流。[相机 Python 示例](board/CAMERAS.md) |
| `N300Client(selected=(... ,))`、`Mid360Client(selected=(... ,))` | 来自 `s600_sensors.client` 的 ROS 节点。用话题后缀选择通道，如 `("imu_raw",)`、`("points",)`。已有 ROS 应用负责节点和 executor 的生命周期。 |
| `suite.imu`、`suite.lidar` | `latest[key]` 为 ROS 消息，`sequences[key]` 为本客户端累计接收数。`age(key)` 为最后接收后的秒数，`fresh(key, max_age)` 检查新鲜度，`rates()` 返回各通道的近期接收频率、累计数和年龄。 |
| `suite.imu.json("sample")`、`suite.lidar.points()` | 前者解析 N300 姿态摘要，使用姿态前检查 `ready`。后者返回完整结构化 NumPy 点数组，保留 `x, y, z, intensity, tag, offset_time, time, timestamp`。 |

首次访问 `latest[key]`、`image()`、`points()` 或 `json()` 前先检查该键已收到消息。重复读取缓存会读到同一帧。要处理每一条**收到的**消息，可在 rclpy/rclcpp 中创建自己的订阅回调，把计算或写盘移出回调，并监测时间戳和丢样计数。高频传感器消息使用与发布者兼容的 Best Effort QoS。静态 TF、相机外参和 IMU 标定的持久性设置见相机分册。

## 服务、日志与连续性

以下是只读命令。第一条列出七个采集服务的状态、主进程和自动重启计数。服务为 `active` 后，还可检查实际帧到达情况。

```bash
systemctl show -p Id -p ActiveState -p MainPID -p NRestarts \
  realsense-camera@{head_d457,chest_d430}.service oak-camera@chassis_oak_d_pro.service \
  uvc-camera@{left_wrist_rgb,right_wrist_rgb}.service \
  n300-imu.service mid360-lidar.service
journalctl -u oak-camera@chassis_oak_d_pro.service --since "10 minutes ago" --no-pager
ros2 param get /n300_driver preview_hz
ros2 param get /mid360_driver publish_hz
```

| 操作 | 板端入口与影响 |
| --- | --- |
| 七设备短时验收 | `python3 -m s600_sensors.verify --seconds 15 --output /tmp/s600-verify.json`。临时增加订阅并采样，检查五相机、N300、MID360、消息字段和质量计数。加 `--no-cameras` 只验惯导和雷达。 |
| 10 分钟全流压力测试 | `python3 -m s600_sensors.stress --seconds 600 --output "/tmp/s600-stress-$(date +%Y%m%d-%H%M%S)"`。会增加板端 CPU 和内存负载。输出目录内的 `report.json` 含逐流间隔、时间戳、服务状态、整机 CPU、内存、温度及回环流量。该工具也检查可选的 `s600-camera-watchdog.service`，未启用它时服务前置检查会记录异常。PC 预览的连续性需在 PC 侧另测。 |
| 单设备启停、重启与开机状态 | 用 `systemctl is-enabled` 核对开机状态，维护时对上表中的一个 unit 使用 `sudo systemctl start/stop/restart` 对应的子命令。停止或重启会影响所有读取这台设备的应用。 |
| 查看或持久化配置 | 板端 `realsense_config/cameras.json` 保存相机身份与端口，各别名目录保存相机配置。`sensor_config/n300.yaml`、`sensor_config/mid360.yaml` 保存惯导和雷达启动参数。允许在线修改的相机项、需要重启的配置和各自命令见两份设备分册。 |
| 看门狗、采集优先级、DDS 调优与休眠策略 | 部署工具提供 `--camera-watchdog`、`--protect-acquisition`、`--tune-dds` 和 `--prevent-sleep`。看门狗监测在运行且 USB 在线的 RealSense 源帧，默认启动宽限 30 秒、停滞阈值 8 秒。电源策略会修改板端系统设置。[部署与恢复说明](../s600_sensors/README.md) |
| 验证启停隔离 | `python3 -m s600_sensors.verify_lifecycle` 会实际停启 N300 和 MID360，适用于可接受采集中断的维护时段。五相机也有独立的绑定、服务与隔离验证。[五相机维护](board/CAMERAS.md) |

**当前底盘验收（2026-12-02）**　新名称 `chassis_oak_d_pro` 下的 15 秒板端采样测得彩色 60.01 Hz、原生深度 30.01 Hz。九路流均未触发停顿检测。PC 在底盘详情页收到了 RGB、深度和两路灰度。

**切换 RGB 60 Hz 前的硬件验收（2026-12-02）**　底盘的独立 Python 客户端及统一 Python 客户端均收到约 30 Hz 的彩色、原生深度、左右灰度、对齐深度和 XYZ 点云，BMI270 约 100–101 Hz。七设备 15 秒验收通过，头部为 USB 2 的 15 Hz 档位。板端话题、坐标系以及 PC 预览记录见 [OAK 板端接口](../oak_camera/README.md)。

**历史验收（头部和底盘仍为旧组合）**　2026 年 12 月 1 日在 S600 上运行上述 15 秒七设备验收，22 项检查全部通过。头部与底盘 RGB 分别收到 59.80 和 59.86 Hz，胸部深度 30.00 Hz，左右腕 RGB 分别为 60.20 和 60.00 Hz。N300 原始、融合姿态与第二个独立订阅者的频率均在验收范围，MID360 点布局及逐点字段通过检查。更长时段的板端和 PC 结果见[连续性记录](SHOWCASE.md#实机负载与连续性)。

### 专项调试与集成

| 功能 | 入口与条件 |
| --- | --- |
| 总装 ROS 工作区 | `n300_imu` 和 `mid360_lidar` 都提供 ament 包与 launch 文件。若使用 launch 接管采集，先停对应 systemd 服务并传入现场 YAML。其他算法只需订阅现有发布者。[构建与 launch 命令](../s600_sensors/README.md#配置部署与总装) |
| N300 原始串口记录与硬件配置 | 在串口可独占的维护时段，`n300_imu.raw_stream` 可输出原始测量 JSONL，`n300_imu.configure` 可写设备的波特率和输出设置。独立分析工具支持记录回放与姿态算法对比。选项及操作位置见 [N300 驱动文档](../n300_imu/README.md)。 |
| MID360 发现与网络检查 | `python3 -m mid360_lidar.probe --interface 雷达网口` 用于本机部署的专用网口。驱动提供 UDP 发现、设备参数查询、点包与内置 IMU 解码。网口地址和路由修复的执行条件见 [MID360 驱动文档](../mid360_lidar/README.md)。 |

## 记录与回放

PC 界面的快照用于保留当前预览图或抽样点云。板端需要保留原始消息、完整点字段和消息头时，可以用 rosbag2 录制选定话题。**本次核对的 S600 镜像未提供 `ros2 bag` 子命令**。以下示例适用于已安装 Jazzy 的 rosbag2 命令及存储插件的板端。在同一终端按 Ctrl+C 正常结束录制后，再执行查看和回放。

```bash
bag_dir="$HOME/s600-imu-lidar-$(date +%Y%m%d-%H%M%S)"
ros2 bag record -o "$bag_dir" --topics /n300/imu_raw /mid360/points
ros2 bag info "$bag_dir"
ROS_DOMAIN_ID=100 ros2 bag play "$bag_dir"
```

回放示例使用独立的 ROS 域 100。希望读取回放的算法应使用相同的域，现场采集继续使用域 99。需要相机图像、标定或静态变换时，将对应话题加入录制列表，并核对 QoS、接收计数和可用磁盘空间。[rosbag2 Jazzy 命令参考](https://github.com/ros2/rosbag2/blob/jazzy/README.md#record)

[工程首页](../README.md) · [五相机接口](board/CAMERAS.md) · [N300 PRO 与 MID360 接口](board/IMU-LIDAR.md)
