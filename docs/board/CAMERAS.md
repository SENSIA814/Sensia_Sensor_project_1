# 五相机板端接口

头部与胸部 RealSense、底盘 OAK-D Pro AF 和两台腕部 UVC 相机各由一个 systemd 服务管理。头部为移到头部的原底盘模组，SDK 枚举名为 D455。头部使用 `head_d457`，底盘使用 `chassis_oak_d_pro`。每台相机的 ROS 节点名和话题前缀均为 `/camera/<别名>`。在已部署的 S600 终端运行以下命令，可读取当前注册表、服务启动配置和本次 USB 连接信息。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m realsense_multi.catalog
ros2 node info /camera/head_d457
```

| 别名 | 本车当前图像档位 | 其他输出 |
| --- | --- | --- |
| `head_d457` | 12 月 3 日 USB 3 为彩色 640×480 @ 60 Hz、深度和双红外 640×480 @ 30 Hz；此前 USB 2 档位为彩色 424×240 @ 15 Hz、深度和左红外 480×270 @ 15 Hz，`enable_infra1=true`、`enable_infra2=false` | 对齐深度、点云及原始和合并运动流以已启用的话题为准 |
| `chassis_oak_d_pro` | OAK 彩色和对齐深度 640×360，原生深度与两路灰度 640×400。保存目标为 RGB 60 Hz、深度和双目灰度 30 Hz。USB 2 High-Speed 档位下图像最高 10 Hz | 无纹理 XYZ、BMI270 陀螺仪与加速度、合并 IMU、设备诊断 |
| `chest_d430` | 深度和双红外 640×480 @ 30 Hz | 无 RGB 纹理的点云 |
| `left_wrist_rgb`、`right_wrist_rgb` | MJPEG 1280×720 @ 60 Hz | 按订阅输出 RGB8 或 JPEG，另有 V4L2 状态 |

## ROS 2 话题

下表列的是相机前缀之后的路径。运行时输出取决于模组能力、USB 链路及已启用的流。光学坐标轴为 X 向右、Y 向下、Z 向前。

| 后缀或共享话题 | 消息与使用方式 |
| --- | --- |
| `color/image_raw` | `sensor_msgs/msg/Image`，RGB8，每个像素按 R、G、B 排列。 |
| `color/image_raw/compressed` | 腕部 `sensor_msgs/msg/CompressedImage`。支持直通的 V4L2 后端交付相机原生 MJPEG。OpenCV 仅提供 BGR 时会重新编码。 |
| `depth/image_rect_raw` | `sensor_msgs/msg/Image`，16UC1，单位毫米。0 表示无有效距离。 |
| `infra1/image_rect_raw`、`infra2/image_rect_raw` | `sensor_msgs/msg/Image`，RealSense 为左右红外单通道图，OAK 为校正后的左右目灰度图。 |
| `aligned_depth_to_color/image_raw` | 头部 RealSense 和底盘 OAK 对齐到彩色相机视角的 16 位深度图，单位毫米。 |
| `aligned_depth_to_infra1/image_raw`、`aligned_depth_to_infra1/camera_info` | RealSense 驱动可暴露左红外视角的对齐深度及对应相机内参，依当前设备图核对。OAK 只提供彩色视角对齐深度。彩色对齐的内参在 `aligned_depth_to_color/camera_info`。应配对使用同一目标视角的深度和内参。 |
| `depth/color/points` | `sensor_msgs/msg/PointCloud2`，XYZ 以米计。胸部 D430、底盘 OAK 都使用此话题名。OAK 以校正右目为原点，只有三个 float32 字段 `x/y/z`。依照消息的 `fields`、`point_step`、`row_step` 解释布局。 |
| `gyro/sample`、`accel/sample`、`imu` | 头部 RealSense 和底盘 OAK 的 `sensor_msgs/msg/Imu`。角速度单位 rad/s，加速度单位 m/s²。OAK 在陀螺仪的时刻插值加速度，合并话题包含两种惯性量，姿态字段标记为不可用。 |
| `<图像流>/camera_info` | `sensor_msgs/msg/CameraInfo`，读取尺寸、内参和畸变参数。当前腕部相机未标定，`k[0] == 0`。 |
| `<流>/metadata`、`gyro/imu_info`、`accel/imu_info`、`extrinsics/*` | RealSense 按当前启用的流发布的帧元数据、IMU 标定和同机外参。用 `ros2 topic list -t` 查看本机驱动暴露的名称和类型。 |
| `status` | 腕部 `std_msgs/msg/String`，载荷为 JSON，包括在线状态、实际档位、帧率、错误和硬件控制值。OAK 的同名 JSON 记录 USB 速度、各流计数、年龄和序号缺口。 |
| `/tf_static`、`/diagnostics` | 全局共享的 TF 和诊断。以相机 frame 前缀及 hardware ID / 状态名称区分设备。跨相机或机器人安装外参需另行标定。 |

```bash
ros2 topic list -t | grep '^/camera/head_d457/'
ros2 topic info /camera/head_d457/depth/image_rect_raw --verbose
ros2 topic echo /camera/head_d457/depth/camera_info --once --qos-reliability best_effort
ros2 topic echo /camera/head_d457/extrinsics/depth_to_color --once --qos-durability transient_local --qos-reliability reliable
ros2 topic echo /camera/left_wrist_rgb/status --once
ros2 topic hz /camera/right_wrist_rgb/color/image_raw
```

图像订阅使用兼容 SensorData 的 Best Effort QoS。外参、IMU 标定和静态 TF 使用可靠、Transient Local 的订阅便于接收之前已经发布的信息。测量腕部原始 RGB 的频率会触发解码。用完按 `Ctrl+C` 释放订阅。

RealSense 驱动按启用的流提供帧元数据，头部可覆盖 `color`、`depth`、`infra1`、`infra2`、`gyro`、`accel`。D430 提供深度和两路红外元数据。RealSense 可提供从深度到两路红外的外参，带彩色和运动模组的头部相机还可提供到彩色、陀螺仪和加速度计的外参。帧元数据、运动传感器标定、同机外参依次使用 `realsense2_camera_msgs` 包中的 `Metadata`、`IMUInfo` 和 `Extrinsics` 消息。对齐深度的话题可通过 `ros2 topic info /camera/head_d457/aligned_depth_to_infra1/image_raw --verbose` 检查发布者，再用 `ros2 topic hz` 检查实际出帧。

## RealSense 实例服务与标定动作

RealSense 驱动暴露以下实例接口。底盘 OAK 的查询命令见下方「底盘 OAK-D Pro AF」。地址统一在 `/camera/<别名>/` 下。可用性还取决于相机型号、固件与 SDK。读取标定结果时要检查响应中的 `success` 和 `error_message`。

| 名称 | ROS 类型 | 作用与影响 |
| --- | --- | --- |
| `device_info` | `realsense2_camera_msgs/srv/DeviceInfo` | 空请求。响应包括设备名、序列号、固件、USB 类型、传感器和物理端口。 |
| `calib_config_read` | `realsense2_camera_msgs/srv/CalibConfigRead` | 空请求。读取设备支持的标定配置，成功时返回 `calib_config` 字符串。 |
| `calib_config_write` | `realsense2_camera_msgs/srv/CalibConfigWrite` | 将请求中的 `calib_config` 交给设备写入，可能修改设备标定。使用前须确认型号支持、配置格式和备份。 |
| `hw_reset` | `std_srvs/srv/Empty` | 请求设备硬件复位，会中断该相机当前采集。 |
| `triggered_calibration` | `realsense2_camera_msgs/action/TriggeredCalibration` | 校准动作接收 `json` 目标，反馈 `progress`，结果包含成功状态、错误、标定和健康值。是否支持执行取决于具体硬件与固件。 |

以下是只读查询。更换 `camera_node` 可检查另一台 RealSense。在当前 S600 的 Jazzy 镜像上，可以用 `ros2 node info` 查看动作服务端。

```bash
camera_node=/camera/head_d457
ros2 node info "$camera_node"
ros2 service list -t | grep "^$camera_node/"
ros2 service call "$camera_node/device_info" realsense2_camera_msgs/srv/DeviceInfo '{}'
ros2 service call "$camera_node/calib_config_read" realsense2_camera_msgs/srv/CalibConfigRead '{}'
ros2 service type "$camera_node/calib_config_write"
ros2 service type "$camera_node/hw_reset"
```

## 底盘 OAK-D Pro AF

底盘使用 IMX378 彩色、两颗 OV9282 灰度传感器和 BMI270，服务为 `oak-camera@chassis_oak_d_pro.service`。原生深度的像素对应校正右目，彩色图的像素对应 `aligned_depth_to_color/image_raw`。各流的 `camera_info` 给出这一尺度下的内参。图像和点云使用各自消息头的光学坐标系，IMU 使用设备原生惯性坐标系。

在已部署的 S600 终端加载文首环境后运行。状态从正在运行的驱动读取，适用于同时连接 PC 预览时检查。

```bash
oak=/camera/chassis_oak_d_pro
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
ros2 topic echo /camera/chassis_oak_d_pro/depth/image_rect_raw sensor_msgs/msg/Image --field encoding --once --qos-reliability best_effort
systemctl is-active oak-camera@chassis_oak_d_pro.service
ros2 param get "$oak" mxid
ros2 param get "$oak" rgb_fps
ros2 param get "$oak" fps
ros2 param get "$oak" imu_hz
ros2 topic echo "$oak/status" --once
ros2 topic echo "$oak/depth/camera_info" --once --qos-reliability best_effort
ros2 topic echo "$oak/depth/color/points" --field fields --once --qos-reliability best_effort
ros2 topic hz "$oak/color/image_raw"
```

`rgb_fps` 是彩色频率目标，`fps` 是深度和双目灰度频率目标，最后一条显示此订阅者收到的频率。板端启动目标在 `realsense_config/chassis_oak_d_pro/camera.yaml` 的 `ros__parameters` 中，`rgb_fps` 接受 1–60，`fps` 接受 1–30。驱动在非 SuperSpeed 链路上将图像目标限制为最多 10 FPS。MXID、有效 FPS 和 IMU 目标频率是只读 ROS 参数。可在设备状态的 `profiles`、`active_config`、`age_s`、`sequence_gaps` 下查看已协商的档位和采集情况。

板端安装 `realsense2_camera_msgs` 时，OAK 驱动会把 EEPROM 中右目校正光学系到彩色光学系的变换发布到 `extrinsics/depth_to_color`。可用 `ros2 topic echo "$oak/extrinsics/depth_to_color" --once --qos-durability transient_local --qos-reliability reliable` 读取。光学坐标系的同一变换也可从 `/tf_static` 获取。PC 获取匹配的标定、深度及时间戳相差不超过 50 ms 的彩色帧后，为投影落在彩色画面内的点着色。板端订阅 `depth/color/points` 始终得到原生 XYZ。

**从旧底盘迁移**　这是一次硬件变更。以下预览命令适用于仍登记旧底盘 RealSense、已将其移至头部并接好新 OAK 的板卡。需要可被板端 Python 导入的 DepthAI 2.30.x。首次登记时让 OAK 设备可由探测进程独占。

```bash
python3 -m oak_camera.install_service
python3 -m oak_camera.probe
read -rp '已核对的底盘 OAK MXID：' OAK_MXID
read -rp '原底盘 RealSense 的完整序列号：' PREVIOUS_SERIAL
python3 -m oak_camera.register --mxid "$OAK_MXID" --previous-serial "$PREVIOUS_SERIAL" --move-chassis-to-head
```

确认两处安装位置后，给最后一条命令追加 `--apply` 执行迁移。它会备份注册表和服务状态，短暂停止受影响的采集，切换绑定并等待新图像。如果旧版本已经将同一台 OAK 登记为 `chassis_d457`，只需提供 OAK 的 MXID 迁移名称。用户程序及 RViz 配置中的底盘话题和坐标系前缀都要改为 `chassis_oak_d_pro`。已使用新别名的板卡可直接读取数据。[按 MXID 迁移步骤](../../oak_camera/README.md#在另一块已部署的-s600-上更换相机)

## Python 读取

底盘使用 `oak_camera.client.CameraClient`，可传入安装位别名或已登记的 OAK MXID。下面的例子订阅底盘 OAK 的原生深度和 XYZ 点云，在十秒内分别收到新样本后退出。五相机通用的 `realsense_multi.client.CameraClient` 也支持 RealSense 和 UVC。两台腕部可能报告相同序列号，请使用左右腕别名。

```python
from time import monotonic
import rclpy
from oak_camera.client import CameraClient

depth_key = "depth/image_rect_raw"
cloud_key = "depth/color/points"
rclpy.init()
camera = CameraClient("chassis_oak_d_pro", streams=(depth_key, cloud_key))
try:
    deadline = monotonic() + 10
    while monotonic() < deadline:
        camera.poll(timeout=0.05)
        if camera.fresh(depth_key) and camera.fresh(cloud_key):
            depth_mm = camera.image(depth_key)
            cloud_msg = camera.latest[cloud_key]
            xyz_rgb = camera.points(max_points=18000)
            print(depth_mm.dtype, depth_mm.shape, cloud_msg.header.frame_id, xyz_rgb.shape)
            break
    else:
        raise TimeoutError("请核对相机别名、服务和启用的话题")
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

- `latest[key]` 是最近一次收到的原始消息，`sequences[key]` 是接收计数。`fresh(key, max_age=0.5)` 检查本地接收年龄。比较图像与点云是否同帧时，使用各自的 `header.stamp`。
- `image()` 默认读取 `color/image_raw` 并返回可独立修改的 NumPy 副本。深度为二维 uint16，RGB 为三通道 uint8。
- `points(max_points=400000)` 按给定上限抽样并过滤无效 XYZ，返回 float32 的 N×6 数组，前三列为米，后三列为 0–255 的 RGB。无颜色字段时使用显示色。完整原始点云保存在 `latest["depth/color/points"]`。
- `streams=None` 发现并订阅设备话题，显式传后缀元组可降低开销。`tf_static` 和 `diagnostics` 单独订阅并按本机筛选。已有 ROS executor 可直接添加相机节点。统一访问五台相机、惯导和雷达可用 `SensorSuite(cameras=(...), camera_streams=(...))`。

只看某台相机的接收计数可运行 `python3 -m realsense_multi.client --camera chest_d430 --seconds 5`。该命令默认订阅各可用流。板端驱动独占 USB，算法使用 ROS 订阅即可与工作台并行。

## 参数、档位与持久配置

```bash
ros2 param list /camera/head_d457
ros2 param get /camera/head_d457 rgb_camera.color_profile
ros2 param describe /camera/left_wrist_rgb exposure_time_absolute
ros2 param get /camera/left_wrist_rgb auto_exposure
```

| 参数或参数组 | 作用及约束 |
| --- | --- |
| `enable_color`、`enable_depth`、`enable_infra1`、`enable_infra2`、`enable_gyro`、`enable_accel` | RealSense 启动时将保存的请求与设备实际能力取交集。启用、停用或变更档位可能导致该流短暂停顿。 |
| `rgb_camera.color_profile`、`depth_module.depth_profile`、`depth_module.infra_profile` | 字符串形如 `640,480,60`。运行时匹配对应格式和受支持的尺寸、频率。USB 2 链路会优先尝试较低带宽档位。USB 3 恢复后重启该相机会重新选择保存的目标。 |
| `gyro_fps`、`accel_fps`、`unite_imu_method` | RealSense 的原始运动流频率与合并方式。具体支持值取决于当前驱动与模组。 |
| `align_depth.enable`、`pointcloud__neon_.enable`、`pointcloud__neon_.stream_filter`、`pointcloud__neon_.allow_no_texture_points` | 控制对齐、板端点云及纹理选择。项目适配驱动中的 NEON 参数有双下划线。使用现场 `ros2 param list` 给出的精确拼写。 |
| 腕部 `color_profile` | 必须为硬件列出的 MJPG 档位，格式为无空格的 `宽,高,整数帧率`。应用不同档位会重新打开当前相机。 |
| 腕部曝光、白平衡 | 手动曝光先设置 `auto_exposure=1`。`exposure_time_absolute` 单位为 100 µs。手动白平衡先关闭 `white_balance_automatic`。`white_balance_temperature` 以 K 计。 |
| 腕部其他 V4L2 控制 | 亮度、对比度、饱和度、色相、伽马、增益、锐度、背光补偿、电源频率等按实际硬件注册。布尔类型使用 `true/false`，整数值必须满足范围和步长，菜单只接受已列出选项。 |

下例会调整左腕当前曝光。执行前用 `ros2 param get` 记录原值，需要恢复时按相同方式设置。

```bash
ros2 param set /camera/left_wrist_rgb auto_exposure 1
ros2 param set /camera/left_wrist_rgb exposure_time_absolute 100
ros2 param get /camera/left_wrist_rgb exposure_time_absolute
```

一次普通 `ros2 param set` 调整运行值。要在下次启动重用参数，在工作台「参数调试」中选中该行、勾选「保存为启动参数」并应用。桥接器在设备接受修改后锁定并原子写入该相机的配置。身份、端口、ROS 名称和 frame 等固定字段受保护。某些 RealSense 参数须重新启用数据流或重启该相机才生效。可在板端检查默认位置下的配置：

| 路径（相对部署目录） | 内容 |
| --- | --- |
| `realsense_config/cameras.json` | 别名、命名空间、固定硬件绑定与能力。RealSense 按序列号，底盘 OAK 按 MXID，左右腕按 USB 物理 capture 端口。 |
| `realsense_config/<别名>/camera.yaml` | 该设备的持久启动目标。 |
| `realsense_config/<别名>/inventory.json` | RealSense SDK 清单、DepthAI 设备与协商档位，或 UVC 格式与控制范围。 |
| `realsense_config/<别名>/runtime.yaml`、`status.json` | 前者为 RealSense 启动时生成的实际参数。后者记录该设备运行状态、配置或降档信息。 |
| `realsense_config/preview_composition.json` | 每台 RealSense 是否启用进程内预览接收。 |

## 设备生命周期与维护命令

在板端用 `systemctl` 操作单台服务。可将 `head_d457` 替换为另一台 RealSense 的别名，底盘使用 `oak-camera@` 前缀，腕部使用 `uvc-camera@` 前缀。停止或重启会影响正在订阅该设备的所有程序。

```bash
systemctl status realsense-camera@head_d457.service --no-pager
journalctl -u uvc-camera@right_wrist_rgb.service -n 40 --no-pager
sudo systemctl restart realsense-camera@head_d457.service
```

| 任务 | 命令与影响 |
| --- | --- |
| 发现 RealSense | 加载 SDK 和 ROS 环境后执行 `python3 -m realsense_multi.discover`。扫描连接的 Intel 设备并生成配置。保留已登记的 OAK 和腕部条目。首次接入其他相机时核对实际序列号与安装位置。 |
| 注册腕部 | `ls -l /dev/v4l/by-path/*-video-index0` 找候选端口，确认对应手腕后使用下方登记命令。驱动核对 VID:PID 和设备类型。 |
| 安装服务 | 板端以 SDK 所属用户运行 `python3 -m realsense_multi.install_services` 或 `python3 -m uvc_camera.install_services`，需要可用的非交互 sudo。RealSense 安装器会禁用既有的单相机 `d457-camera.service`，两种安装器均启用并立即启动对应实例。 |
| 启停与开机状态 | 单台支持 `sudo systemctl start`、`stop`、`restart` 加相应 unit 名。用 `systemctl is-active`、`systemctl is-enabled` 检查当前状态与开机设置。 |
| 更换腕部端口 | `python3 -m uvc_camera.rebind --camera left_wrist_rgb --device "$WRIST_PORT"` 备份注册表和相关配置，停止指定腕部服务，更新经过验证的绑定后启动该服务。 |
| 恢复腕部 USB | 先 `python3 -m uvc_camera.recover --camera right_wrist_rgb --dry-run` 核验设备，移除 `--dry-run` 后执行单设备复位。会短暂中断该路采集。 |
| 迁移旧版 RealSense 安装位名称 | `python3 -m realsense_multi.rename_cameras` 预览与预设安装位置匹配的重命名计划。核对无误后再加 `--apply`。实际迁移会备份配置并切换对应服务与命名空间。 |
| 切换进程内预览 | 原生组件构建后用 `python3 -m realsense_multi.composition chest_d430` 启用，追加 `--disable` 回退。该命令仅保存配置。执行 `sudo systemctl restart realsense-camera@chest_d430.service` 后生效。 |

```bash
# 在 S600 上，为已确认安装位置的左腕相机登记物理端口
read -rp '左腕完整 capture by-path：' WRIST_PORT
python3 -m uvc_camera.register --alias left_wrist_rgb --device "$WRIST_PORT" \
  --display-name 'Left Wrist RGB' --order 40
```

有硬件的维护时段可使用 [五相机集成说明](../../realsense_multi/README.md) 中的并发接收与隔离验证。PC 接收端的 `python3 -m realsense_multi.verify --duration 30 --host "$S600_HOST" --user "$S600_USER"` 会同时订阅五台相机并写出验收结果。涉及停止服务、改参数或 USB 复位的专项验证需与正在使用设备的进程协调。

[返回板端 API 手册](../S600_BOARD_API.md) · [工程 README](../../README.md) · [OAK 专用 Python 客户端](../../oak_camera/client.py) · [通用相机客户端](../../realsense_multi/client.py) · [UVC 参数校验源码](../../uvc_camera/device.py)
