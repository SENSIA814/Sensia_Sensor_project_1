# 七台设备的 ROS 2 发布话题

2026-12-03 01:29（上海）从 S600 的八个采集与滤波节点读取 DDS 图。下表列出 **86 个不同的完整话题名**，同名共享话题合并在最后一表。发布者存在说明端点已注册，实际接收帧率和停顿记录见[十分钟压力测试](../validation/2026-12-03.md)。

可靠性列使用 ROS 2 的 Best Effort 或 Reliable。持久性为 Volatile 或 Transient Local，后者适合新订阅者获取已发布的标定或静态 TF。表内包含 RealSense 校准动作的反馈和状态，服务与参数名在[实机图谱 JSON](ros2-graph.json)中按节点列出。[按设备查 Python 用法](README.md)

## 头部 RealSense

[设备 README 与 Python 示例](head_d457/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/camera/head_d457/accel/imu_info` | `realsense2_camera_msgs/msg/IMUInfo` | Reliable | Transient Local |
| `/camera/head_d457/accel/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/accel/sample` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/camera/head_d457/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/aligned_depth_to_infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/aligned_depth_to_infra1/image_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/color/image_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/color/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/depth/color/points` | `sensor_msgs/msg/PointCloud2` | Reliable | Volatile |
| `/camera/head_d457/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/depth/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/extrinsics/depth_to_accel` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/head_d457/extrinsics/depth_to_color` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/head_d457/extrinsics/depth_to_gyro` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/head_d457/extrinsics/depth_to_infra1` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/head_d457/extrinsics/depth_to_infra2` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/head_d457/gyro/imu_info` | `realsense2_camera_msgs/msg/IMUInfo` | Reliable | Transient Local |
| `/camera/head_d457/gyro/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/gyro/sample` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/camera/head_d457/imu` | `sensor_msgs/msg/Imu` | Reliable | Volatile |
| `/camera/head_d457/infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/infra1/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/infra2/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/head_d457/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/head_d457/infra2/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/head_d457/triggered_calibration/_action/feedback` | `realsense2_camera_msgs/action/TriggeredCalibration_FeedbackMessage` | Reliable | Volatile |
| `/camera/head_d457/triggered_calibration/_action/status` | `action_msgs/msg/GoalStatusArray` | Reliable | Transient Local |

## 胸部 D430

[设备 README 与 Python 示例](chest_d430/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/camera/chest_d430/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/chest_d430/depth/color/points` | `sensor_msgs/msg/PointCloud2` | Reliable | Volatile |
| `/camera/chest_d430/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/chest_d430/depth/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/chest_d430/extrinsics/depth_to_infra1` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/chest_d430/extrinsics/depth_to_infra2` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/chest_d430/infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/chest_d430/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/chest_d430/infra1/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/chest_d430/infra2/camera_info` | `sensor_msgs/msg/CameraInfo` | Reliable | Volatile |
| `/camera/chest_d430/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | Reliable | Volatile |
| `/camera/chest_d430/infra2/metadata` | `realsense2_camera_msgs/msg/Metadata` | Reliable | Volatile |
| `/camera/chest_d430/triggered_calibration/_action/feedback` | `realsense2_camera_msgs/action/TriggeredCalibration_FeedbackMessage` | Reliable | Volatile |
| `/camera/chest_d430/triggered_calibration/_action/status` | `action_msgs/msg/GoalStatusArray` | Reliable | Transient Local |

## 底盘 OAK-D Pro AF

[设备 README 与 Python 示例](chassis_oak_d_pro/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/camera/chassis_oak_d_pro/accel/sample` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/color/image_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/depth/color/points` | `sensor_msgs/msg/PointCloud2` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/depth/image_rect_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/extrinsics/depth_to_color` | `realsense2_camera_msgs/msg/Extrinsics` | Reliable | Transient Local |
| `/camera/chassis_oak_d_pro/gyro/sample` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/imu` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/infra1/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/infra1/image_rect_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/infra2/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/infra2/image_rect_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/chassis_oak_d_pro/status` | `std_msgs/msg/String` | Reliable | Volatile |

## 左腕 RGB

[设备 README 与 Python 示例](left_wrist_rgb/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/camera/left_wrist_rgb/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/left_wrist_rgb/color/image_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/left_wrist_rgb/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Best Effort | Volatile |
| `/camera/left_wrist_rgb/status` | `std_msgs/msg/String` | Reliable | Volatile |

## 右腕 RGB

[设备 README 与 Python 示例](right_wrist_rgb/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/camera/right_wrist_rgb/color/camera_info` | `sensor_msgs/msg/CameraInfo` | Best Effort | Volatile |
| `/camera/right_wrist_rgb/color/image_raw` | `sensor_msgs/msg/Image` | Best Effort | Volatile |
| `/camera/right_wrist_rgb/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Best Effort | Volatile |
| `/camera/right_wrist_rgb/status` | `std_msgs/msg/String` | Reliable | Volatile |

## N300 PRO 惯导

[设备 README 与 Python 示例](n300_pro/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/n300/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | Volatile |
| `/n300/filter_diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | Volatile |
| `/n300/imu` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/n300/imu_raw` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/n300/mag` | `sensor_msgs/msg/MagneticField` | Best Effort | Volatile |
| `/n300/pressure` | `sensor_msgs/msg/FluidPressure` | Best Effort | Volatile |
| `/n300/raw` | `std_msgs/msg/String` | Best Effort | Volatile |
| `/n300/raw_binary` | `std_msgs/msg/UInt8MultiArray` | Best Effort | Volatile |
| `/n300/sample` | `std_msgs/msg/String` | Best Effort | Volatile |
| `/n300/temperature` | `sensor_msgs/msg/Temperature` | Best Effort | Volatile |

## Livox MID360 雷达

[设备 README 与 Python 示例](mid360/README.md)

| 话题全名 | 消息类型 | 可靠性 | 持久性 |
|---|---|---|---|
| `/mid360/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable | Volatile |
| `/mid360/imu` | `sensor_msgs/msg/Imu` | Best Effort | Volatile |
| `/mid360/points` | `sensor_msgs/msg/PointCloud2` | Best Effort | Volatile |

## 共享话题

| 话题 | 消息类型 | 可靠性 / 持久性 | 本次发布节点 |
|---|---|---|---|
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable / Volatile | `/camera/head_d457`, `/camera/chest_d430`, `/camera/chassis_oak_d_pro`, `/camera/left_wrist_rgb`, `/camera/right_wrist_rgb` |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | Reliable / Volatile | `/camera/head_d457`, `/camera/chest_d430`, `/camera/chassis_oak_d_pro`, `/camera/left_wrist_rgb`, `/camera/right_wrist_rgb`, `/n300_driver`, `/n300_eskf`, `/mid360_driver` |
| `/rosout` | `rcl_interfaces/msg/Log` | Reliable / Transient Local | `/camera/head_d457`, `/camera/chest_d430`, `/camera/chassis_oak_d_pro`, `/camera/left_wrist_rgb`, `/camera/right_wrist_rgb`, `/n300_driver`, `/n300_eskf`, `/mid360_driver` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Reliable / Transient Local | `/camera/head_d457`, `/camera/chest_d430`, `/camera/chassis_oak_d_pro`, `/camera/left_wrist_rgb`, `/camera/right_wrist_rgb` |
