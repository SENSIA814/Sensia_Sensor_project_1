# 头部 RealSense · SDK D455

头部用于观察前方彩色画面、深度、双红外、点云和机内运动。曾装在底盘的 RealSense 已移至此处，SDK 枚举型号为 D455，工程沿用安装位别名 `head_d457`。

**本次启动档位（2026-12-03）**　RGB 640×480 @ 60 Hz；原生深度和左右红外 640×480 @ 30 Hz；陀螺仪 200 Hz、加速度计 100 Hz。此时左右红外均启用，`unite_imu_method=2` 对独立惯性报告做时间插值。12 月 2 日 USB 2 档位曾将彩色降至 424×240、深度及左红外降至 480×270、15 Hz，并关闭右红外。 这里给出驱动配置。实际接收率和丢帧情况见[项目展示页](../../SHOWCASE.md)。

## 在 S600 上读取第一条消息

每个新终端先加载板端环境。该设备的 ROS 节点为 `/camera/head_d457`，采集服务为 `realsense-camera@head_d457.service`。以下命令均与已运行的采集服务并行。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active realsense-camera@head_d457.service
ros2 topic echo /camera/head_d457/depth/image_rect_raw --once --field header.frame_id --qos-reliability best_effort
python3 -m realsense_multi.client --camera head_d457 --seconds 5
```

PC 在工程目录运行 `./启动S600传感器工作台.sh`，在「全部传感器」中选择头部卡片。远程面板提供图像和状态预览，板端算法通过以下接口获取原始数据。

## ROS 2 发布话题

表中是 2026-12-03 直接按本机节点名枚举到的发布端。QoS 的 `R/V` 表示 Reliable、Volatile，`B/V` 表示 Best Effort、Volatile，`R/T` 表示 Reliable、Transient Local。CLI 查看实时图像可指定 `--qos-reliability best_effort`；想拿到已经发布的一次性标定，需指定 `--qos-reliability reliable --qos-durability transient_local`。发布者存在与当前有新帧要分别检查。

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/camera/head_d457/accel/imu_info` | `realsense2_camera_msgs/msg/IMUInfo` | R/T | `accel/imu_info` | 加速度计标定，含 `data[12]`、`noise_variances[3]`、`bias_variances[3]`。 |
| `/camera/head_d457/accel/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `accel/metadata` | 加速度计帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |
| `/camera/head_d457/accel/sample` | `sensor_msgs/msg/Imu` | B/V | `accel/sample` | 加速度 `linear_acceleration.{x,y,z}`，m/s²，包含重力响应。 |
| `/camera/head_d457/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `aligned_depth_to_color/camera_info` | 对齐到彩色的深度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | R/V | `aligned_depth_to_color/image_raw` | 对齐到彩色的深度，16UC1，每个整数代表 1 mm，零值表示距离无效。 |
| `/camera/head_d457/aligned_depth_to_infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `aligned_depth_to_infra1/camera_info` | 对齐到左红外的深度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/aligned_depth_to_infra1/image_raw` | `sensor_msgs/msg/Image` | R/V | `aligned_depth_to_infra1/image_raw` | 对齐到左红外的深度，16UC1，每个整数代表 1 mm，零值表示距离无效。 |
| `/camera/head_d457/color/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `color/camera_info` | 彩色的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/color/image_raw` | `sensor_msgs/msg/Image` | R/V | `color/image_raw` | RGB8 彩色图，H×W×3，uint8；用 `header.stamp` 对齐其他流。 |
| `/camera/head_d457/color/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `color/metadata` | 彩色帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |
| `/camera/head_d457/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `depth/camera_info` | 原生深度的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/depth/color/points` | `sensor_msgs/msg/PointCloud2` | R/V | `depth/color/points` | 深度点云，XYZ 单位 m。颜色可用性由纹理配置与实际 `fields` 决定。 |
| `/camera/head_d457/depth/image_rect_raw` | `sensor_msgs/msg/Image` | R/V | `depth/image_rect_raw` | 原生深度，16UC1，每个整数代表 1 mm，零值表示距离无效。 |
| `/camera/head_d457/depth/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `depth/metadata` | 原生深度帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |
| `/camera/head_d457/extrinsics/depth_to_accel` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_accel` | 从深度到加速度计坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/head_d457/extrinsics/depth_to_color` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_color` | 从深度到彩色坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/head_d457/extrinsics/depth_to_gyro` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_gyro` | 从深度到陀螺仪坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/head_d457/extrinsics/depth_to_infra1` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_infra1` | 从深度到左红外坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/head_d457/extrinsics/depth_to_infra2` | `realsense2_camera_msgs/msg/Extrinsics` | R/T | `extrinsics/depth_to_infra2` | 从深度到右红外坐标的刚体变换，列主序 `rotation[9]` 和米制 `translation[3]`。 |
| `/camera/head_d457/gyro/imu_info` | `realsense2_camera_msgs/msg/IMUInfo` | R/T | `gyro/imu_info` | 陀螺仪标定，含 `data[12]`、`noise_variances[3]`、`bias_variances[3]`。 |
| `/camera/head_d457/gyro/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `gyro/metadata` | 陀螺仪帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |
| `/camera/head_d457/gyro/sample` | `sensor_msgs/msg/Imu` | B/V | `gyro/sample` | 角速度 `angular_velocity.{x,y,z}`，rad/s。 |
| `/camera/head_d457/imu` | `sensor_msgs/msg/Imu` | R/V | `imu` | 合并角速度（rad/s）与加速度（m/s²）。使用 `header.stamp`，姿态估计请单独实现或使用独立惯导。 |
| `/camera/head_d457/infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `infra1/camera_info` | 左红外的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | R/V | `infra1/image_rect_raw` | 左红外图，mono8，每个像素为 0–255 的亮度值。 |
| `/camera/head_d457/infra1/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `infra1/metadata` | 左红外帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |
| `/camera/head_d457/infra2/camera_info` | `sensor_msgs/msg/CameraInfo` | R/V | `infra2/camera_info` | 右红外的内参和像素几何，`width/height/k/d/r/p`。与同流图像配对读取。 |
| `/camera/head_d457/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | R/V | `infra2/image_rect_raw` | 右红外图，mono8，每个像素为 0–255 的亮度值。 |
| `/camera/head_d457/infra2/metadata` | `realsense2_camera_msgs/msg/Metadata` | R/V | `infra2/metadata` | 右红外帧元数据。读取 `header`、用 `json.loads(msg.json_data)` 解析固件提供的字段。 |

### 共享话题与 ROS 协议话题

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/camera/head_d457/triggered_calibration/_action/feedback` | `realsense2_camera_msgs/action/TriggeredCalibration_FeedbackMessage` | R/V | ROS ActionClient | 校准动作反馈，含目标 ID 与 `feedback.progress`。有进行中的目标时更新。 |
| `/camera/head_d457/triggered_calibration/_action/status` | `action_msgs/msg/GoalStatusArray` | R/T | ROS ActionClient | 校准动作目标状态；执行记录可通过 ROS 2 动作客户端查询。 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | R/V | `diagnostics` | 本机诊断项与状态等级。按 `status[].hardware_id` 或状态名称筛选。 |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | R/V | 原生 rclpy | 全图参数变更事件。按 `node` 等于本机节点全名筛选。 |
| `/rosout` | `rcl_interfaces/msg/Log` | R/T | 原生 rclpy | 节点日志。可按 `name`、`level` 与 `stamp` 筛选。 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | R/T | `tf_static` | 本机固定坐标变换。按 `transforms[].child_frame_id` 的设备前缀筛选。 |

节点还订阅共享的 `/parameter_events`（`rcl_interfaces/msg/ParameterEvent`）。相机数据源是 USB 设备，控制通过下列参数与设备服务完成。

图像内参对应同一流的像素网格。光学坐标系通常为 X 向右、Y 向下、Z 向前，取实际消息的 `header.frame_id`。设备内部静态 TF 可用于同机变换，机器人安装位姿需另行标定。生成的 `_action` 接口由 ROS 动作客户端管理。

## 板端 Python

下例初始化一个 ROS 节点，显式选择需要的数据流，等待一帧后退出。可将代码保存为 Python 文件并在已加载环境的 S600 终端运行。

```python
from time import monotonic
import rclpy
from realsense_multi.client import CameraClient

rclpy.init()
key = "depth/image_rect_raw"
camera = CameraClient("head_d457", streams=(key,))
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

导入 `realsense_multi.client.CameraClient`，调用 `CameraClient("head_d457", streams=(... ,))`。本机也支持按已登记的唯一序列号解析。私有话题的 Python 键为上表全名去掉 `/camera/head_d457/` 后的部分。以下方法可直接用于自定义算法。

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
| `json.loads(camera.latest["depth/metadata"].json_data)` | 先 `import json`，可将 `depth` 换成表中其他有元数据的流。外参和 IMU 标定直接按 ROS 消息字段读取。 |
| `camera.latest["tf_static"]`、`camera.latest["diagnostics"]` | 共享 TF 与诊断由客户端独立订阅，并过滤到本机。系统日志和参数事件通过原生 rclpy 订阅。 |
| `camera.discover()`、`camera.destroy_node()` | 重扫本机命名空间，或释放订阅。客户端还会约每 2 秒发现新增话题。 |

使用 `streams=None` 会发现并订阅可用流，包括可能触发附加计算的流。多设备程序可使用 `from s600_sensors.client import SensorSuite`，通过 `with SensorSuite(cameras=("head_d457",), camera_streams=("depth/image_rect_raw",)) as suite:` 获取 `suite.cameras["head_d457"]`。相机代理在独立进程订阅，提供 `latest/sequences/fresh/image` 和 `points`。N300 和 MID360 的回调由 `suite.spin_once(timeout=0.02)` 驱动。

## 设备服务与校准动作

从 Python 调用服务时可通过 `camera.create_client(服务类型, "/camera/head_d457/服务名")` 创建客户端，等待服务后使用 `call_async(request)`，并用现有 executor 或 `rclpy.spin_until_future_complete` 驱动回调。例如，


```python
from realsense2_camera_msgs.srv import DeviceInfo

# 在已创建 camera 且已初始化 rclpy 的代码内使用
query = camera.create_client(DeviceInfo, "/camera/head_d457/device_info")
if query.wait_for_service(timeout_sec=3):
    future = query.call_async(DeviceInfo.Request())
    rclpy.spin_until_future_complete(camera, future, timeout_sec=3)
    if future.done() and future.result() is not None:
        print(future.result().device_name, future.result().usb_type_descriptor)
```

校准动作名为 `/camera/head_d457/triggered_calibration`，类型 `realsense2_camera_msgs/action/TriggeredCalibration`。Python 使用 `rclpy.action.ActionClient`。目标为 `json`，反馈为 `progress`，结果含 `success/error_msg/calibration/health`。端点由驱动创建，具体模组和固件决定能否执行。运行校准、写标定或复位会影响采集。

<details>
<summary>展开此节点全部 ROS 服务名称与类型</summary>

| 服务全名 | 服务类型 | 用途 |
| --- | --- | --- |
| `/camera/head_d457/calib_config_read` | `realsense2_camera_msgs/srv/CalibConfigRead` | 空请求。读取标定配置，响应含 `success/error_message/calib_config`。 |
| `/camera/head_d457/calib_config_write` | `realsense2_camera_msgs/srv/CalibConfigWrite` | 提交 `calib_config` 写设备标定，结果含 `success/error_message`。仅用于确认型号和备份后的维护。 |
| `/camera/head_d457/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` | 按名称读取参数描述、类型、只读属性和范围。 |
| `/camera/head_d457/device_info` | `realsense2_camera_msgs/srv/DeviceInfo` | 空请求。返回设备名、序列号、固件版本、USB 描述、传感器与物理端口。 |
| `/camera/head_d457/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` | 按名称查询各参数类型。 |
| `/camera/head_d457/get_parameters` | `rcl_interfaces/srv/GetParameters` | 按名称读取当前值。 |
| `/camera/head_d457/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` | 查询 ROS 接口的类型描述。 |
| `/camera/head_d457/hw_reset` | `std_srvs/srv/Empty` | 设备硬件复位，会中断此相机的采集。 |
| `/camera/head_d457/list_parameters` | `rcl_interfaces/srv/ListParameters` | 按前缀和深度枚举参数名称。 |
| `/camera/head_d457/set_parameters` | `rcl_interfaces/srv/SetParameters` | 逐项设置可写参数，查看各项结果。 |
| `/camera/head_d457/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 将一组参数作为单次更新提交。 |
| `/camera/head_d457/triggered_calibration/_action/cancel_goal` | `action_msgs/srv/CancelGoal` | 校准动作协议，取消已提交的目标。 |
| `/camera/head_d457/triggered_calibration/_action/get_result` | `realsense2_camera_msgs/action/TriggeredCalibration_GetResult` | 校准动作协议，读取目标结果。 |
| `/camera/head_d457/triggered_calibration/_action/send_goal` | `realsense2_camera_msgs/action/TriggeredCalibration_SendGoal` | 校准动作协议，提交标定目标。 |

</details>

### 运行参数

`depth_module.depth_profile` 与 `depth_module.infra_profile` 使用 `宽,高,帧率`。按 `enable_*` 检查各流开关。头部另有 `rgb_camera.color_profile`、`gyro_fps`、`accel_fps` 和 `unite_imu_method`。板端点云开关为 `pointcloud__neon_.enable`。可用节点参数核对当前档位，再从消息到达时间测量订阅频率。

<details>
<summary>展开参数名称与类型索引（本轮节点实际列出 176 项）</summary>

名称来自本轮板端 ROS 参数清单，类型和只读标记对照同驱动的设备参数描述记录。固件、已加载处理块和当前硬件会影响参数集合，实际接入时可用下方 `ros2 param list` 刷新。

| ROS 类型 | 描述符只读 | 参数名 |
| --- | --- | --- |
| bool | 否 | `align_depth.enable`、`colorizer.enable`、`colorizer.histogram_equalization_enabled`、`decimation_filter.enable`、`depth_module.auto_exposure_limit_toggle` |
| bool | 否 | `depth_module.auto_exposure_mode`、`depth_module.auto_gain_limit_toggle`、`depth_module.emitter_always_on`、`depth_module.emitter_frequency`、`depth_module.emitter_on_off` |
| bool | 否 | `depth_module.enable_auto_exposure`、`depth_module.error_polling_enabled`、`depth_module.global_time_enabled`、`depth_module.hdr_enabled`、`depth_module.output_trigger_enabled` |
| bool | 否 | `depth_module.thermal_compensation`、`diagnostic_updater.use_fqn`、`disparity_filter.enable`、`disparity_to_depth.enable`、`enable_accel` |
| bool | 否 | `enable_color`、`enable_depth`、`enable_gyro`、`enable_infra`、`enable_infra1` |
| bool | 否 | `enable_infra2`、`enable_rgbd`、`enable_sync`、`filter_by_sequence_id.enable`、`hdr_merge.enable` |
| bool | 否 | `hold_back_imu_for_frames`、`hole_filling_filter.enable`、`initial_reset`、`motion_module.enable_motion_correction`、`motion_module.global_time_enabled` |
| bool | 否 | `pointcloud__neon_.allow_no_texture_points`、`pointcloud__neon_.enable`、`pointcloud__neon_.ordered_pc`、`publish_tf`、`rgb_camera.auto_exposure_priority` |
| bool | 否 | `rgb_camera.backlight_compensation`、`rgb_camera.enable_auto_exposure`、`rgb_camera.enable_auto_white_balance`、`rgb_camera.global_time_enabled`、`rotation_filter.enable` |
| bool | 否 | `spatial_filter.enable`、`temporal_filter.enable`、`use_sim_time` |
| bool | 是 | `start_type_description_service` |
| double | 否 | `angular_velocity_cov`、`clip_distance`、`colorizer.max_distance`、`colorizer.min_distance`、`depth_module.laser_power` |
| double | 否 | `diagnostic_updater.period`、`diagnostics_period`、`linear_accel_cov`、`reconnect_timeout`、`rgb_camera.white_balance` |
| double | 否 | `rotation_filter.rotation`、`spatial_filter.filter_smooth_alpha`、`temporal_filter.filter_smooth_alpha`、`tf_publish_rate`、`wait_for_device_timeout` |
| integer | 否 | `accel_fps`、`align_depth.frames_queue_size`、`colorizer.color_scheme`、`colorizer.frames_queue_size`、`colorizer.stream_filter` |
| integer | 否 | `colorizer.stream_format_filter`、`colorizer.stream_index_filter`、`colorizer.visual_preset`、`decimation_filter.filter_magnitude`、`decimation_filter.frames_queue_size` |
| integer | 否 | `decimation_filter.stream_filter`、`decimation_filter.stream_format_filter`、`decimation_filter.stream_index_filter`、`depth_module.auto_exposure_limit`、`depth_module.auto_exposure_roi.bottom` |
| integer | 否 | `depth_module.auto_exposure_roi.left`、`depth_module.auto_exposure_roi.right`、`depth_module.auto_exposure_roi.top`、`depth_module.auto_gain_limit`、`depth_module.emitter_enabled` |
| integer | 否 | `depth_module.exposure`、`depth_module.frames_queue_size`、`depth_module.gain`、`depth_module.inter_cam_sync_mode`、`depth_module.sequence_id` |
| integer | 否 | `depth_module.sequence_name`、`depth_module.sequence_size`、`depth_module.visual_preset`、`filter_by_sequence_id.frames_queue_size`、`filter_by_sequence_id.sequence_id` |
| integer | 否 | `gyro_fps`、`hdr_merge.frames_queue_size`、`hole_filling_filter.frames_queue_size`、`hole_filling_filter.holes_fill`、`hole_filling_filter.stream_filter` |
| integer | 否 | `hole_filling_filter.stream_format_filter`、`hole_filling_filter.stream_index_filter`、`motion_module.frames_queue_size`、`motion_module.gyro_sensitivity`、`occupancy_occupied_threshold` |
| integer | 否 | `pointcloud__neon_.filter_magnitude`、`pointcloud__neon_.frames_queue_size`、`pointcloud__neon_.stream_filter`、`pointcloud__neon_.stream_format_filter`、`pointcloud__neon_.stream_index_filter` |
| integer | 否 | `rgb_camera.auto_exposure_roi.bottom`、`rgb_camera.auto_exposure_roi.left`、`rgb_camera.auto_exposure_roi.right`、`rgb_camera.auto_exposure_roi.top`、`rgb_camera.brightness` |
| integer | 否 | `rgb_camera.contrast`、`rgb_camera.exposure`、`rgb_camera.frames_queue_size`、`rgb_camera.gain`、`rgb_camera.gamma` |
| integer | 否 | `rgb_camera.hue`、`rgb_camera.power_line_frequency`、`rgb_camera.saturation`、`rgb_camera.sharpness`、`rotation_filter.frames_queue_size` |
| integer | 否 | `rotation_filter.stream_filter`、`rotation_filter.stream_format_filter`、`rotation_filter.stream_index_filter`、`spatial_filter.filter_magnitude`、`spatial_filter.filter_smooth_delta` |
| integer | 否 | `spatial_filter.frames_queue_size`、`spatial_filter.holes_fill`、`spatial_filter.stream_filter`、`spatial_filter.stream_format_filter`、`spatial_filter.stream_index_filter` |
| integer | 否 | `temporal_filter.filter_smooth_delta`、`temporal_filter.frames_queue_size`、`temporal_filter.holes_fill`、`temporal_filter.stream_filter`、`temporal_filter.stream_format_filter` |
| integer | 否 | `temporal_filter.stream_index_filter`、`unite_imu_method` |
| integer | 是 | `qos_overrides./parameter_events.publisher.depth` |
| string | 否 | `accel_info_qos`、`accel_qos`、`color_info_qos`、`color_qos`、`depth_info_qos` |
| string | 否 | `depth_module.depth_format`、`depth_module.depth_profile`、`depth_module.infra1_format`、`depth_module.infra2_format`、`depth_module.infra_format` |
| string | 否 | `depth_module.infra_profile`、`depth_qos`、`gyro_info_qos`、`gyro_qos`、`infra1_info_qos` |
| string | 否 | `infra1_qos`、`infra2_info_qos`、`infra2_qos`、`infra_info_qos`、`infra_qos` |
| string | 否 | `pointcloud__neon_.pointcloud_qos`、`rgb_camera.color_format`、`rgb_camera.color_profile` |
| string | 是 | `base_frame_id`、`camera_name`、`device_type`、`json_file_path`、`qos_overrides./parameter_events.publisher.durability` |
| string | 是 | `qos_overrides./parameter_events.publisher.history`、`qos_overrides./parameter_events.publisher.reliability`、`rosbag_filename`、`serial_no`、`tf_prefix` |
| string | 是 | `usb_port_id` |

</details>


```bash
ros2 node info /camera/head_d457
ros2 param list /camera/head_d457
ros2 param describe /camera/head_d457 depth_module.depth_profile
ros2 param get /camera/head_d457 depth_module.depth_profile
ros2 topic info --verbose /camera/head_d457/depth/image_rect_raw
journalctl -u realsense-camera@head_d457.service -n 30 --no-pager
```

持久配置在 `~/s600_sensors/realsense_config/head_d457/camera.yaml`，相机注册表记录该别名对应的硬件绑定。操作服务、改档位前应考虑该设备的在用订阅者。

[七设备索引](../README.md) · [五相机设备管理](../../board/CAMERAS.md) · [板端综合调用](../../S600_BOARD_API.md) · [客户端源码](../../../realsense_multi/client.py)

## 工作台实机画面

本次压测总览的头部卡片显示 RGB 640×480、USB 3 档位；头部和底盘相机在顶栏分列。

[![本次压测总览的头部卡片显示 RGB 640×480、USB 3 档位；头部和底盘相机在顶栏分列。](../../../assets/ui/20261203-stress/pc-overview.webp)](../../../assets/ui/20261203-stress/pc-overview.webp)
