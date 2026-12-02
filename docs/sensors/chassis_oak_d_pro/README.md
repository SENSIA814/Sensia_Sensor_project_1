# 底盘 Luxonis OAK-D Pro AF

底盘相机按 DepthAI MXID 绑定。IMX378 提供彩色，左右 OV9282 提供校正灰度和立体深度，BMI270 提供原始角速度和加速度。算法既可按 RGB 像素查询对齐深度，也可读取右目坐标系的 XYZ。

**本次启动档位（2026-12-03）**　RGB 640×360 @ 60 Hz，原生深度与左右灰度 640×400 @ 30 Hz，彩色对齐深度 640×360 @ 30 Hz，IMU 目标 100 Hz。12 月 2 日曾出现 USB 2 High-Speed 档位，驱动将图像频率限制为最多 10 Hz。查询实时 `status.data` 中的 `device.usb_speed` 与 `active_config` 可区分当前链路和登记时的设备快照。 这里给出驱动配置。实际接收率和丢帧情况见[项目展示页](../../SHOWCASE.md)。

## 在 S600 上读取第一条消息

每个新终端先加载板端环境。该设备的 ROS 节点为 `/camera/chassis_oak_d_pro`，采集服务为 `oak-camera@chassis_oak_d_pro.service`。以下命令均与已运行的采集服务并行。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active oak-camera@chassis_oak_d_pro.service
ros2 topic echo /camera/chassis_oak_d_pro/aligned_depth_to_color/image_raw --once --field header.frame_id --qos-reliability best_effort
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
```

PC 在工程目录运行 `./启动S600传感器工作台.sh`，在「全部传感器」中选择底盘卡片。远程面板提供图像和状态预览，板端算法通过以下接口获取原始数据。

## ROS 2 发布话题

表中是 2026-12-03 直接按本机节点名枚举到的发布端。QoS 的 `R/V` 表示 Reliable、Volatile，`B/V` 表示 Best Effort、Volatile，`R/T` 表示 Reliable、Transient Local。CLI 查看实时图像可指定 `--qos-reliability best_effort`；想拿到已经发布的一次性标定，需指定 `--qos-reliability reliable --qos-durability transient_local`。发布者存在与当前有新帧要分别检查。

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/camera/chassis_oak_d_pro/accel/sample` | `sensor_msgs/msg/Imu` | B/V | `accel/sample` | 加速度 `linear_acceleration.{x,y,z}`，m/s²，包含重力响应。 |
| `/camera/chassis_oak_d_pro/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `aligned_depth_to_color/camera_info` | 对齐到彩色的深度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/chassis_oak_d_pro/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | B/V | `aligned_depth_to_color/image_raw` | 对齐到彩色的深度，16UC1，每个整数代表 1 mm，零值表示距离无效。 |
| `/camera/chassis_oak_d_pro/color/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `color/camera_info` | 彩色的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/chassis_oak_d_pro/color/image_raw` | `sensor_msgs/msg/Image` | B/V | `color/image_raw` | RGB8 彩色图，H×W×3，uint8；用 `header.stamp` 对齐其他流。 |
| `/camera/chassis_oak_d_pro/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `depth/camera_info` | 原生深度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/chassis_oak_d_pro/depth/color/points` | `sensor_msgs/msg/PointCloud2` | B/V | `depth/color/points` | 按订阅生成右目光学系 XYZ，float32 米制，`point_step=12`。 |
| `/camera/chassis_oak_d_pro/depth/image_rect_raw` | `sensor_msgs/msg/Image` | B/V | `depth/image_rect_raw` | 原生深度，16UC1，每个整数代表 1 mm，零值表示距离无效。 |
| `/camera/chassis_oak_d_pro/extrinsics/depth_to_color` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_color` | 从深度到彩色坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/chassis_oak_d_pro/gyro/sample` | `sensor_msgs/msg/Imu` | B/V | `gyro/sample` | 角速度 `angular_velocity.{x,y,z}`，rad/s。 |
| `/camera/chassis_oak_d_pro/imu` | `sensor_msgs/msg/Imu` | B/V | `imu` | 合并角速度（rad/s）与加速度（m/s²）。使用 `header.stamp`，姿态估计请单独实现或使用独立惯导。 |
| `/camera/chassis_oak_d_pro/infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `infra1/camera_info` | 左目校正灰度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/chassis_oak_d_pro/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | B/V | `infra1/image_rect_raw` | 左目校正灰度图，mono8，每个像素为 0–255 的亮度值。 |
| `/camera/chassis_oak_d_pro/infra2/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `infra2/camera_info` | 右目校正灰度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/chassis_oak_d_pro/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | B/V | `infra2/image_rect_raw` | 右目校正灰度图，mono8，每个像素为 0–255 的亮度值。 |
| `/camera/chassis_oak_d_pro/status` | `std_msgs/msg/String` | R/V | `status` | JSON 状态字符串。读 `online/device/profiles/active_config/frames/age_s/sequence_gaps/clouds_published`。 |

### 共享话题与 ROS 协议话题

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | R/V | `diagnostics` | 本机诊断项与状态等级。按 `status[].hardware_id` 或状态名称筛选。 |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | R/V | 原生 rclpy | 全图参数变更事件。按 `node` 等于本机节点全名筛选。 |
| `/rosout` | `rcl_interfaces/msg/Log` | R/T | 原生 rclpy | 节点日志。可按 `name`、`level` 与 `stamp` 筛选。 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | R/T | `tf_static` | 本机固定坐标变换。按 `transforms[].child_frame_id` 的设备前缀筛选。 |

本机节点直接从 USB 获取数据，控制由参数服务处理。本次节点图中订阅端数量为 0。

原生深度、右目灰度和板端点云使用 `chassis_oak_d_pro_depth_optical_frame`，左目灰度使用 `chassis_oak_d_pro_infra1_optical_frame`，彩色与对齐深度使用 `chassis_oak_d_pro_color_optical_frame`。光学轴 X 向右、Y 向下、Z 向前。BMI270 使用 `chassis_oak_d_pro_imu_native_frame`；本机只发布已标定的光学 TF。应用按真实消息头对时，组合 IMU 在陀螺时刻插值加速度。

图像与点云发布队列深度为 2，IMU 为 64。有效深度像素反投影为 XYZ，彩色映射是 PC 端显示功能。外参话题需要板端已安装 `realsense2_camera_msgs`，该话题的类型名保留了兼容接口。

## 板端 Python

下例初始化一个 ROS 节点，显式选择需要的数据流，等待一帧后退出。可将代码保存为 Python 文件并在已加载环境的 S600 终端运行。

```python
from time import monotonic
import rclpy
from oak_camera.client import CameraClient

rclpy.init()
key = "aligned_depth_to_color/image_raw"
camera = CameraClient("chassis_oak_d_pro", streams=(key,))
try:
    deadline = monotonic() + 8
    while monotonic() < deadline and not camera.fresh(key):
        camera.poll(timeout=0.05)
    if camera.fresh(key):
        msg = camera.latest[key]
        depth_mm = camera.image(key)
        print(msg.header.frame_id, depth_mm.shape, depth_mm.dtype)
        y, x = depth_mm.shape[0] // 2, depth_mm.shape[1] // 2
        print("中心像素深度 (mm)", int(depth_mm[y, x]))
    else:
        raise TimeoutError("八秒内未收到所选流，请检查相机服务、连接和启用的档位")
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

### 访问其他数据

导入 `oak_camera.client.CameraClient`，调用 `CameraClient("chassis_oak_d_pro", streams=(... ,))`。OAK 还可以使用唯一的注册 MXID。私有话题的 Python 键为上表全名去掉 `/camera/chassis_oak_d_pro/` 后的部分。以下方法可直接用于自定义算法。

| 调用 | 数据与行为 |
| --- | --- |
| `camera.poll(timeout=0.05)` | 处理一次 ROS 回调并返回最近消息的字典。已有 executor 时可直接加入 `camera` 并由 executor 驱动。 |
| `camera.latest[key]` | 原始 ROS 消息。先用 `key in camera.latest` 或 `fresh` 确认已收到数据。 |
| `camera.sequences.get(key, 0)`、`camera.received.get(key)` | 本客户端的接收计数与最近到达的单调时钟秒值。 |
| `camera.fresh(key, max_age=0.5)` | 检查新鲜度；消息对时应使用消息头时间戳。 |
| `camera.image(key)` | 复制 Image 消息为 NumPy 数组；RGB 为 H×W×3 uint8，单通道灰度为 H×W uint8，深度为 H×W uint16。仅对上表存在的 Image 类型使用。 |
| `camera.points(max_points=400000)` | 须订阅 `depth/color/points`。返回有效点的 N×6 float32 数组，前三列 XYZ（m），后三列 RGB（0–255），无纹理时填充显示色。完整 PointCloud2 在 `latest["depth/color/points"]`。 |
| `camera.latest["depth/camera_info"]` | 读取 `k/d/r/p`、像素尺寸与原生深度对应的坐标系。对齐至彩色时选择对应对齐流的内参。 |
| `camera.latest["gyro/sample"]`、`["accel/sample"]`、`["imu"]` | 原始及组合惯性量，分别读取 `angular_velocity`、`linear_acceleration` 和 `header.stamp`。 |
| `json.loads(camera.latest["status"].data)` | 先 `import json`，在选流中包含 `status`。返回本机驱动状态字典。 |
| `camera.latest["tf_static"]`、`camera.latest["diagnostics"]` | 共享 TF 与诊断由客户端独立订阅，并过滤到本机。系统日志和参数事件通过原生 rclpy 订阅。 |
| `camera.discover()`、`camera.destroy_node()` | 重扫本机命名空间，或释放订阅。客户端还会约每 2 秒发现新增话题。 |

使用 `streams=None` 会发现并订阅可用流，包括可能触发附加计算的流。多设备程序可使用 `from s600_sensors.client import SensorSuite`，通过 `with SensorSuite(cameras=("chassis_oak_d_pro",), camera_streams=("aligned_depth_to_color/image_raw",)) as suite:` 获取 `suite.cameras["chassis_oak_d_pro"]`。相机代理在独立进程订阅，提供 `latest/sequences/fresh/image` 和 `points`。N300 和 MID360 的回调由 `suite.spin_once(timeout=0.02)` 驱动。

## ROS 服务与参数

<details>
<summary>展开此节点全部 ROS 服务名称与类型</summary>

| 服务全名 | 服务类型 | 用途 |
| --- | --- | --- |
| `/camera/chassis_oak_d_pro/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` | 按名称读取参数描述、类型、只读属性和范围。 |
| `/camera/chassis_oak_d_pro/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` | 按名称查询各参数类型。 |
| `/camera/chassis_oak_d_pro/get_parameters` | `rcl_interfaces/srv/GetParameters` | 按名称读取当前值。 |
| `/camera/chassis_oak_d_pro/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` | 查询 ROS 接口的类型描述。 |
| `/camera/chassis_oak_d_pro/list_parameters` | `rcl_interfaces/srv/ListParameters` | 按前缀和深度枚举参数名称。 |
| `/camera/chassis_oak_d_pro/set_parameters` | `rcl_interfaces/srv/SetParameters` | 逐项设置可写参数，查看各项结果。 |
| `/camera/chassis_oak_d_pro/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 将一组参数作为单次更新提交。 |

</details>

### 运行参数

`rgb_fps`、`fps`、`imu_hz`、`mxid` 四项由驱动注册为只读。前两项反映协商后的图像档位。持久配置文件中 `rgb_fps` 接受 1–60，`fps` 接受 1–30。

<details>
<summary>展开参数名称与类型索引（本轮节点实际列出 6 项）</summary>

名称来自本轮板端 ROS 参数清单，类型和只读标记对照同驱动的设备参数描述记录。固件、已加载处理块和当前硬件会影响参数集合，实际接入时可用下方 `ros2 param list` 刷新。

| ROS 类型 | 描述符只读 | 参数名 |
| --- | --- | --- |
| bool | 否 | `use_sim_time` |
| bool | 是 | `start_type_description_service` |
| double | 是 | `fps`、`rgb_fps` |
| integer | 是 | `imu_hz` |
| string | 是 | `mxid` |

</details>


```bash
ros2 node info /camera/chassis_oak_d_pro
ros2 param list /camera/chassis_oak_d_pro
ros2 param describe /camera/chassis_oak_d_pro rgb_fps
ros2 param get /camera/chassis_oak_d_pro rgb_fps
ros2 topic info --verbose /camera/chassis_oak_d_pro/aligned_depth_to_color/image_raw
journalctl -u oak-camera@chassis_oak_d_pro.service -n 30 --no-pager
```

持久配置在 `~/s600_sensors/realsense_config/chassis_oak_d_pro/camera.yaml`，相机注册表记录该别名对应的硬件绑定。操作服务、改档位前应考虑该设备的在用订阅者。

[七设备索引](../README.md) · [五相机设备管理](../../board/CAMERAS.md) · [板端综合调用](../../S600_BOARD_API.md) · [客户端源码](../../../oak_camera/client.py)

## 工作台实机画面

底盘 OAK 的 RGB、深度和左右灰度。此页截图采自 12 月 2 日 USB 2 档位（10 fps）；12 月 3 日压测时已协商到 USB 3。

[![底盘 OAK 的 RGB、深度和左右灰度。此页截图采自 12 月 2 日 USB 2 档位（10 fps）；12 月 3 日压测时已协商到 USB 3。](../../../assets/ui/current/oak-images.webp)](../../../assets/ui/current/oak-images.webp)
