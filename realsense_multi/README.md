# S600 多相机工作台 · RealSense + Wrist RGB

文中的 `diagnostics/` 路径是运行工具时使用的本机输出目录。实机历史记录和现场影像保存在采集端，仓库提供源码、测试和复现实验的命令。

> 五相机界面现已扩展为统一传感器工作台，加入 N300 PRO 与 MID360。启动原脚本即可进入，详见 [统一 Python / ROS 2 接口说明](../s600_sensors/README.md)。下文相机接口与配置继续有效。

S600 独立采集、PC 暗色远程监看、每台相机单独的 Python 对象与 ROS 2 命名空间。已部署到 `sunrise@192.168.1.135`，板端目录为 `/home/sunrise/d457_driver`。

## 当前设备与数据

2026-11-30 实机验证：

| 相机别名 | 序列号 | 当前连接 | 采集模式 | 传感器 |
|---|---|---|---|---|
| `head_d457` · Head D457（头部） | `234222303969` | USB 3.2，已恢复实测 | RGB 640×480 @ 60；深度 / 双红外 @ 30 FPS | RGB、深度、双红外、彩色点云、陀螺仪、加速度计 |
| `chest_d430` · Chest D430（胸口） | `143322073322` | USB 3.2 | 深度 / 双红外 640×480 @ 30 FPS | 深度、双红外、无 RGB 纹理点云 |
| `chassis_d457` · Chassis D457（底盘） | `235422300386` | USB 3.2 | RGB 640×480 @ 60；深度 / 双红外 @ 30 FPS | RGB、深度、双红外、彩色点云、陀螺仪、加速度计 |
| `left_wrist_rgb` · Left Wrist RGB（左腕） | 无唯一序列号，绑定 USB 物理端口 | USB 2.0 | MJPEG 1280×720 @ 60，发布 RGB8 | RGB、V4L2 画面参数 |
| `right_wrist_rgb` · Right Wrist RGB（右腕） | 无唯一序列号，绑定 USB 物理端口 | USB 2.0，独立控制器 | MJPEG 1280×720 @ 60，发布 RGB8 | RGB、V4L2 画面参数 |

腕部相机均枚举为 DECXIN（`0c45:64ab`），不提供唯一序列号。左右关系通过遮挡左腕镜头实测确认。它们使用 `/dev/v4l/by-path/…-video-index0` 绑定端口，不使用会随插拔变化的 `/dev/videoN`，也不使用重复的 `/dev/v4l/by-id` 链接。

头部和底盘两台物理相机均为 D457；SDK 在 USB 下将它们枚举为 D455。上位机使用物理型号 D457，原始枚举名称保留在 `sdk_model` 和设备信息页。名称固定按序列号绑定，与 USB 插口和发现顺序无关。

底盘 D457 的现场测试确认插头方向会影响这组连接的 USB 协商；2026-11-30 17:37 已再次恢复 USB 3.2 / 5000 Mb/s，并实测通过 RGB 640×480 @ 60 FPS 档位、深度和双红外 @ 30 FPS。请保持已验证成功的插头方向。

每台相机的启动目标独立保存。如果再次连接成 USB 2，重启该相机后会生成低带宽配置并标明降档；恢复 USB 3 后，再点击「重启此相机」重新检测并应用保存的目标。USB 2 模式未提供 D457 右红外流。参数表会定期刷新，以反映驱动重启后的实际值。

D430 的实际 SDK 清单没有 RGB 或 IMU；这也与 [Intel D430 规格](https://www.intel.com/content/www/us/en/products/sku/98320/intel-realsense-depth-module-d430/specifications.html)一致。

## PC 上位机

打开桌面 **RealSense S600 多相机工作台**，或执行：

```bash
# 在 PC 克隆的仓库根目录执行
./启动RealSense多相机工作台.sh
```

原「D457 S600 相机工作台」启动脚本也已转到多相机界面。

- 「全部相机」显示五台相机；Intel 详情页查看 RGB、深度、左右红外、点云、对齐深度、IMU 曲线。腕部详情页只显示实际支持的 RGB、设备状态和参数。
- 「设备与全部信息」包含帧元数据、温度诊断、内外参、TF、固件版本、完整 SDK 档位及启动前选项快照。
- 「参数调试」读取本机参数、范围及只读属性；勾选保存后写入**当前相机**的启动配置。
- 启动、停止、重启只操作当前相机。关闭 PC 窗口不会停止 S600 上的采集。
- 快照按相机别名分目录保存 PNG、16 位深度 PNG、预览 PLY、状态和设备信息。

PC 默认每路预览 8 FPS，点云预览最多 18,000 点；板端 ROS / Python 获取原始采集消息。预览会丢弃积压画面以减少延迟，并非无损录像。

SSH 认证由 OpenSSH 管理。如果会话过期，在 PC 终端运行并输入密码：

```bash
ssh -M -S /tmp/d457_s600_control -o ControlPersist=4h \
  -o StrictHostKeyChecking=yes -fN sunrise@192.168.1.135
```

## S600 Python 调用

先在 **S600** 终端加载环境：

```bash
cd /home/sunrise/d457_driver
source d457_camera/env.sh
python3 -m realsense_multi.catalog
python3 -m realsense_multi.client --camera head_d457
# 也可按完整序列号选择：
python3 -m realsense_multi.client --camera 143322073322
```

同时使用多台相机时，每台一个对象和唯一节点名，交给同一个 executor：

```python
import rclpy
from rclpy.executors import SingleThreadedExecutor
from realsense_multi.client import CameraClient

rclpy.init()
cameras = {alias: CameraClient(alias) for alias in
           ("head_d457", "chest_d430", "chassis_d457", "left_wrist_rgb", "right_wrist_rgb")}
executor = SingleThreadedExecutor()
for camera in cameras.values():
    executor.add_node(camera)
try:
    while rclpy.ok():
        executor.spin_once(timeout_sec=0.05)
        camera = cameras["head_d457"]
        if "color/image_raw" in camera.latest:
            rgb = camera.image("color/image_raw")     # H×W×3 uint8，RGB
        if "depth/image_rect_raw" in camera.latest:
            depth_mm = camera.image("depth/image_rect_raw")  # uint16，毫米
        if "depth/color/points" in camera.latest:
            xyz_rgb = camera.points()                # N×6，XYZ 米 + RGB 0..255
        # camera.latest：原始 ROS 消息；camera.sequences：各话题接收计数
        # 还包括 gyro/sample、accel/sample、imu、camera_info、metadata、
        # extrinsics、tf_static 和 diagnostics，均只属于当前相机。
finally:
    for camera in cameras.values():
        camera.destroy_node()
    executor.shutdown()
    rclpy.shutdown()
```

`CameraClient` 订阅独立的 ROS 驱动，不再次打开 USB，因此可与其他 ROS / Python 消费者同时运行。使用原生 `pyrealsense2.pipeline` 直接占用相机时，应先停止**该相机**的服务，并通过 `config.enable_device(完整序列号)` 固定设备；否则会与已有 USB 采集冲突。

## ROS 2 独立接口

环境为 Jazzy、Domain `99`、仅 S600 本机 DDS 发现；PC 通过 SSH 预览，不需要跨网段 DDS 配置。

| 相机 | ROS 节点 / Topic 前缀 | 独立 systemd 服务 |
|---|---|---|
| Chest D430（胸口） | `/camera/chest_d430` | `realsense-camera@chest_d430.service` |
| Head D457（头部） | `/camera/head_d457` | `realsense-camera@head_d457.service` |
| Chassis D457（底盘） | `/camera/chassis_d457` | `realsense-camera@chassis_d457.service` |
| Left Wrist RGB（左腕） | `/camera/left_wrist_rgb` | `uvc-camera@left_wrist_rgb.service` |
| Right Wrist RGB（右腕） | `/camera/right_wrist_rgb` | `uvc-camera@right_wrist_rgb.service` |

常用 Topic 后缀：

| 数据 | 后缀 | ROS 消息 |
|---|---|---|
| RGB | `/color/image_raw` | `sensor_msgs/msg/Image` |
| 深度 | `/depth/image_rect_raw` | `sensor_msgs/msg/Image` |
| 双红外 | `/infra1/image_rect_raw`、`/infra2/image_rect_raw` | `sensor_msgs/msg/Image` |
| 点云 | `/depth/color/points` | `sensor_msgs/msg/PointCloud2` |
| RGB 对齐深度 | `/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` |
| 陀螺仪 / 加速度 | `/gyro/sample`、`/accel/sample` | `sensor_msgs/msg/Imu` |
| 合并 IMU | `/imu` | `sensor_msgs/msg/Imu`，不包含融合定位姿态 |
| 内参 / 元数据 | `/<stream>/camera_info`、`/<stream>/metadata` | CameraInfo / Metadata |
| IMU 标定 / 外参 | `/gyro/imu_info`、`/accel/imu_info`、`/extrinsics/*` | RealSense 消息 |

只发布硬件与当前配置支持的数据。D430 的点云沿用官方 `/depth/color/points` 话题名，但没有 RGB 纹理。`/tf_static`、`/diagnostics` 是 ROS 共享话题；每台设备的 frame ID 使用自己的别名前缀，Python 客户端和 PC 桥接器会过滤归属。相机间的安装外参没有自动标定，三路点云不做跨相机融合。

```bash
source /home/sunrise/d457_driver/d457_camera/env.sh
ros2 topic list | grep '^/camera/head_d457/'
ros2 topic hz /camera/head_d457/color/image_raw
ros2 param get /camera/head_d457 serial_no
sudo systemctl restart realsense-camera@head_d457.service
```

命名空间与序列号绑定遵循 [官方 realsense-ros 多相机方式](https://github.com/realsenseai/realsense-ros)。本工程把各节点拆为独立服务，便于分别恢复与调试。

## 腕部 RGB 调用与调参

腕部采集使用 `uvc_camera.node`：V4L2 / OpenCV 负责 MJPEG 解码，rclpy 发布 `rgb8` 原始图像，每台相机只有一个 USB 采集进程。S600 上所需 Python、OpenCV、NumPy、PyYAML、ROS 2 Jazzy 和 `v4l2-ctl` 已就绪。PC 和其他板端程序均订阅此进程，避免重复打开 USB。

| 数据 | 左腕 | 右腕 |
|---|---|---|
| RGB 原图 | `/camera/left_wrist_rgb/color/image_raw` | `/camera/right_wrist_rgb/color/image_raw` |
| 内参消息 | `/camera/left_wrist_rgb/color/camera_info` | `/camera/right_wrist_rgb/color/camera_info` |
| 运行状态 / 实时硬件控制值 | `/camera/left_wrist_rgb/status` | `/camera/right_wrist_rgb/status` |

图像为 `sensor_msgs/msg/Image`，1280×720×3、`rgb8`；`status` 为包含 JSON 的 `std_msgs/msg/String`，包括连接状态、实测 FPS、累计帧数、采集档位、错误及 V4L2 控制值。时间戳来自 S600 收到画面的时刻，不代表硬件同步触发。腕部相机没有深度或 IMU；未提供标定时 `CameraInfo.K[0] == 0`。TF 仅定义每台相机自身 link 到 optical frame 的坐标轴转换，没有机器人安装外参。

在 **S600** 上运行：

```bash
cd /home/sunrise/d457_driver
source d457_camera/env.sh
python3 -m realsense_multi.client --camera left_wrist_rgb
ros2 topic hz /camera/right_wrist_rgb/color/image_raw
ros2 param list /camera/left_wrist_rgb
```

Python 中通过 `CameraClient("left_wrist_rgb")` 和 `CameraClient("right_wrist_rgb")` 分别取图；调用 `poll()` 后，`image()` 返回独立的 RGB NumPy 数组。多台对象同时使用时采用上面的 executor 示例。OpenCV 显示前转换 `cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)`。

PC「参数调试」可设置 `brightness`、`contrast`、`saturation`、`hue`、`gamma`、`gain`、`sharpness`、`backlight_compensation`、`power_line_frequency` 等相机实际支持的项目。参数菜单、范围和类型来自 V4L2 清单。勾选「保存为启动参数」后只写入对应相机的 `camera.yaml`；普通 `ros2 param set` 仅修改当前运行值。

- `color_profile`：字符串 `"1280,720,60"`、`"960,720,60"` 或 `"640,480,60"`，修改后仅重开当前相机。
- `auto_exposure`：`3` 为自动，`1` 为手动。手动模式下设置 `exposure_time_absolute`，单位 100 微秒。
- `white_balance_automatic`：先设为 `false`，再设置 `white_balance_temperature`，单位 K。
- `exposure_dynamic_framerate`：默认 `false`，请求限制动态降帧。两台腕部均默认使用手动曝光 10 ms：右腕自动曝光会降帧，左腕自动曝光曾持续输出近黑帧。
- 固定端口、像素格式、frame ID 等身份参数只读。各相机的停止、重启、参数保存互不合并。

```bash
ros2 param set /camera/left_wrist_rgb auto_exposure 1
ros2 param set /camera/left_wrist_rgb exposure_time_absolute 100
sudo systemctl restart uvc-camera@left_wrist_rgb.service
```

**左右腕的默认配置**均保存 `auto_exposure: 1`、`exposure_time_absolute: 100` 和 `color_profile: 1280,720,60`。2026-11-30 右腕对照测试：手动 10 ms 平均 59.94 FPS，切到自动曝光后平均 8.05 FPS，再切回手动后平均 59.95 FPS。`v4l2-ctl --get-parm` 在低帧率时仍报告设定值 60，因此以实测话题帧率为准。

左腕随后确认自动曝光时仍在 60 FPS 出帧，但 8 位灰度均值仅 2.25、99% 分位数为 4，画面接近全黑。仅切换到手动曝光 10 ms 后，均值恢复至 122.5，真实图像恢复且保持约 60 FPS，无需 USB 复位。默认值已修正；验收脚本增加近黑图像检查，避免仅凭帧率和非零像素判断画面可用。光照改变时可独立调整曝光和增益；为维持 60 FPS，曝光时间须低于一帧时长。

右腕曾出现整幅紫色图像，直接 V4L2 / OpenCV 读取也能复现，排除了 ROS 与 PC 工作台显示环节；单独 USB 复位后恢复真实画面。相机内部为何进入该状态尚未确认，不能据此认定具体固件故障或线缆故障。遇到画面异常可在该腕部页面点击 **「USB 复位 / 恢复画面」**；它检查固定端口和 VID:PID，只复位当前相机，再加载其独立启动参数，不复位 USB Hub 或整个控制器。

等效板端命令：

```bash
python3 -m uvc_camera.recover --camera right_wrist_rgb --dry-run
python3 -m uvc_camera.recover --camera right_wrist_rgb
```

两台腕部相机最初共用 PCI `07:00.0` 的 USB 2 总线，双路 MJPEG 启动报 `Not enough bandwidth for altsetting 3`，两路降为 640×480 仍不能共存。现已将左腕绑定到 PCI `05:00.0` / USB 端口 `2`，右腕绑定到 PCI `07:00.0` / USB 端口 `1`，分开控制器后双路成功采集。再次换口后必须显式更新对应别名的端口绑定；程序不会按设备枚举顺序猜测左右关系。

```bash
python3 -m uvc_camera.rebind --camera left_wrist_rgb \
  --device /dev/v4l/by-path/实际端口-video-index0
```

以上路径须替换为实际发现且已确认位置的 UVC capture 路径。重绑定会备份旧清单、保留启动参数并仅重启该腕部服务。USB 断开时只重试原绑定端口；采集读取卡住超过 10 秒时由独立服务重启恢复。

## 配置、部署与验证

板端 `realsense_config/cameras.json` 保存硬件与别名的一一对应：Intel 使用序列号，UVC 使用 USB 物理端口；每个别名目录包含：

- `camera.yaml`：用户保存的启动目标；普通部署不会覆盖。
- `runtime.yaml`：Intel 按当前 USB 能力生成的实际配置。
- `inventory.json`：Intel SDK 能力与标定清单，或 UVC 的格式、控制参数及 USB 信息。
- `status.json`：实际配置、USB 模式及降档原因。

英文代码名统一采用 `位置_型号` 的小写格式；上位机显示 Head D457、Chest D430、Chassis D457。新的 ROS 话题和 TF 使用这些代码名，旧的编号别名已停用。

五个服务均已设置开机启动，旧 `d457-camera.service` 已停用以避免重复占用相机。Intel 驱动使用官方 native V4L2/HID 后端；Python 绑定、udev 规则和 IMU 内核模块沿用已验证的 S600 安装。腕部使用独立 UVC Python 驱动。此次部署属于采集程序与 ROS 接口配置，没有刷写相机硬件固件。

PC 更新代码：`python3 -m tools.deploy_s600_sensors`。新增相机时，在 S600 加载环境后运行 `python3 -m realsense_multi.discover`，再执行 `python3 -m realsense_multi.install_services`，之后重新读取上位机清单。

以上 discovery 仅枚举 Intel，并保留已登记 UVC。UVC 通过 `uvc_camera.register` 显式登记别名与端口，服务安装命令为 `python3 -m uvc_camera.install_services`。代码更新后分别重启需要更新的服务；PC 退出再打开工作台。

已完成的验证保存在 PC `diagnostics/realsense_multi/`，更名前的报告保留当时的编号别名：

- `five_cameras_final.json`：五路并发全部通过，左右腕部 1280×720 RGB 接收约 59.9 / 58.9 FPS；三台 Intel 的图像、点云、IMU（有硬件者）、参数服务及独立 TF 均通过。
- `five_service_audit.json`：五个独立服务均 active / enabled，固定绑定、命名空间和默认启动参数已核对。
- `five_python_validation.json`：五个独立 Python 对象同时收到各自图像、CameraInfo、TF 和诊断；Intel 的深度、红外与点云继续可用。
- `wrist_bridge_validation.json`：PC 控制通道拒绝跨相机修改；参数应用、保存及恢复通过。
- `wrist_isolation_validation.json`：暂停左腕 5 秒时，左腕没有新增图像，右腕收到 292 帧，三台 Intel 分别继续收到 897 / 450 / 892 张图像；其他相机配置文件未改变。左腕参数保存重启测试通过，测试设置已恢复。
- `right_wrist_exposure_comparison.json`：右腕手动 / 自动 / 手动曝光帧率对照；`right_wrist_purple_before_reset.jpg` 与 `right_wrist_manual.jpg` 保留现场排查图像。

- `names_validation.json`、`named_python_validation.json`：历史名称迁移报告，当时 Head D457 离线。头部已在本轮重新接入；`five_cameras_initial.json` 记录三台 Intel 及左腕通过、右腕因同总线带宽不足尚未通过的初测。
- `name_audit.json`：新服务已启用、旧服务已停用，所有非身份采集参数原样保留。

- `final_validation.json`：三台并发图像、点云、IMU、参数服务、序列号、独立 TF 全部通过。
- `usb3_validation.json`：三台同时使用 USB 3 时通过验证，D457 RGB 接收约 60.2 FPS。
- `d457_usb3_restored.json`：确认插头方向后再次恢复 USB 3，RGB 60 FPS 档位、双红外、深度、点云和 IMU 均通过复测。
- `python_validation.json`：三个 S600 Python 对象同时读取原始图像、完整点云及各自传感器信息。
- `isolation_validation.json`：错误相机控制被拒绝；参数保存重启后保留；暂停 D430 的 6 秒内，两台 D455 深度流继续收到 90 / 179 帧。
- 单元测试覆盖身份冲突、跨目录隔离、USB2 降档与恢复、缺失传感器、图像和点云解码、安装位置与序列号绑定、UVC 重复序列号隔离、档位和手动控制约束、单设备复位边界，共 16 项通过。

原 D457 的 IMU 存在默认内参提示，精密用途仍需标定。没有执行整机重启或长时间稳定性试验。
