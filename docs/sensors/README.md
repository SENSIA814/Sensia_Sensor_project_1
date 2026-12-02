# 七台传感器的板端接口

在 S600 上运行感知算法时，五台相机、N300 PRO 和 MID360 各由采集服务持有硬件。算法以订阅者身份接入同一份数据，PC 可以同时打开工作台。下表的档位取自 2026-12-03 本机配置；接收频率、CPU 和停顿须看同一时间窗的记录。[600 秒实测](../validation/2026-12-03.md)

| 设备手册 | 板端选择名 | 常用输出 | Python 入口 |
|---|---|---|---|
| [头部 RealSense（SDK D455）](head_d457/README.md) | `head_d457` | RGB 60 Hz、深度和左右红外 30 Hz，另有对齐深度、彩色点云和运动流 | `realsense_multi.client.CameraClient` |
| [胸部 RealSense D430](chest_d430/README.md) | `chest_d430` | 深度、双红外、无纹理三维点云 | `realsense_multi.client.CameraClient` |
| [底盘 OAK-D Pro AF](chassis_oak_d_pro/README.md) | `chassis_oak_d_pro` | RGB、校正左右灰度、原生及彩色对齐深度、XYZ、BMI270 | `oak_camera.client.CameraClient` |
| [左腕 RGB](left_wrist_rgb/README.md) | `left_wrist_rgb` | 1280×720 MJPEG、按需解码 RGB、内参和控制状态 | `realsense_multi.client.CameraClient` |
| [右腕 RGB](right_wrist_rgb/README.md) | `right_wrist_rgb` | 同规格独立采集，通过右腕 USB 物理端口绑定 | `realsense_multi.client.CameraClient` |
| [N300 PRO](n300_pro/README.md) | `/n300` | 原始惯性量、磁场、温度、气压、原始帧、姿态及诊断 | `s600_sensors.client.N300Client` |
| [Livox MID360](mid360/README.md) | `/mid360` | 带逐点时间、反射强度和标签的点云，雷达内置 IMU、诊断 | `s600_sensors.client.Mid360Client` |

[全部 86 个 ROS 2 话题、消息类型与 QoS](ROS2_TOPICS.md) · [按节点下载发布端、订阅端、服务、参数名和消息字段 JSON](ros2-graph.json) · [S600 部署、日志与录制](../S600_BOARD_API.md)

## 开始读取

在已部署的 **S600 终端**执行。加载环境会选择与采集服务相同的 ROS 2 Jazzy 域、消息包和 DDS 设置。设备手册中的后续板端命令使用这个终端。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m realsense_multi.catalog
ros2 topic list -t
ros2 topic info /camera/chassis_oak_d_pro/depth/image_rect_raw --verbose
```

在 **PC 仓库根目录**运行 `./启动S600传感器工作台.sh`，用首页相应卡片查看图像、点云、姿态与参数。PC 和 S600 之间的预览使用 SSH，板端 ROS 域默认通过本机回环通信。工作台中的预览帧率受选定页面和带宽设置影响。

## 如何选 Python 接口

- **一个传感器、已有 ROS 节点或 executor**。按设备手册创建 `CameraClient(selector, streams=...)`、`N300Client(selected=...)` 或 `Mid360Client(selected=...)`。单独运行时先 `rclpy.init()`，调用 `poll(timeout)`；加入已有 executor 时由该 executor 驱动。结束时 `destroy_node()`，由创建 ROS 上下文的一方调用 `rclpy.shutdown()`。
- **多个传感器、独立 Python 程序**。用 `from s600_sensors.client import SensorSuite`。构造为 `SensorSuite(cameras=(), camera_streams=(...))`，默认订阅 N300 和 MID360。`cameras` 传相机选择名，`camera_streams` 传所选相机共同需要的话题后缀。套件公开 `imu`、`lidar` 和按选择名索引的 `cameras`。在一个线程中调用 `spin_once(timeout=.02)`，用 `with` 或 `close()` 释放订阅。每台相机用独立订阅进程，按需访问 `latest[key]` 时才跨进程取该条消息。
- **已有自己的消息处理流程**。用原生 `rclpy` 对照各页表中的消息类型和 QoS 创建订阅。读取一次静态 TF、外参等缓存消息时，匹配发布者的 Transient Local / Reliable。全局 `/tf_static`、`/diagnostics` 由多个设备共用，按 frame 前缀或硬件标签筛选。

### 取值约定

| 接口 | 返回值和时序 |
|---|---|
| `CameraClient.latest[key]`、`.sequences[key]`、`.received[key]` | 最近一条 ROS 消息、本订阅收到的条数、接收时刻的单调时间。首次消息到达前字典无该键。相机键使用话题后缀。 |
| `CameraClient.fresh(key, max_age=.5)`、`.poll(timeout=.1)` | 按本次接收的年龄判断新鲜度；轮询处理一次回调并返回当前缓存的浅拷贝。 |
| `CameraClient.image(key)`、`.points(max_points=400000)` | 原始图返回独立 NumPy 数组。相机深度为毫米，点云返回抽取的 XYZ 和显示颜色；原始点字段保存在 `latest["depth/color/points"]`。两腕的压缩图像应读 `CompressedImage.data`。 |
| `SensorSuite.cameras[selector]` | 相机代理提供 `latest`、`sequences`、`fresh`、`image`、`points`、`get_name()` 和 `status(refresh=True)`。子进程负责相机回调，主进程继续调用 `suite.spin_once()` 驱动惯导和雷达。 |
| `N300Client` 与 `Mid360Client` | 公开 `latest`、`sequences`、`received`、`poll()`、`age(key)`、`fresh(key)`、`rates()` 和 `json(key)`。仅对 JSON 字符串话题使用 `json()`。雷达另外提供 `points()`，保留完整结构化点字段。 |
| `msg.header.stamp` | 有 Header 的消息用源时间戳进行跨流配对；两个缓存均新鲜只说明接收时间接近。二进制和 JSON 原始帧的时间字段见 N300 手册。 |

每份设备页均有可直接运行的读取示例。要用同一个程序读取底盘深度、惯导和雷达，可直接运行[仓库首页的 SensorSuite 示例](../../README.md#python-与-ros-2-接口)。
