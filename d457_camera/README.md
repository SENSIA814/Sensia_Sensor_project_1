# D457 单相机部署记录与现用入口

现用七设备工作台在 PC 工程根目录通过 `./启动S600传感器工作台.sh` 打开。原底盘 RealSense 已移至头部，SDK 枚举型号为 D455，使用 `head_d457`。现底盘为 OAK-D Pro AF，使用 `chassis_oak_d_pro`。[多相机调用](../realsense_multi/README.md) · [底盘 OAK 接口](../oak_camera/README.md)

如需在 S600 读取这两台相机，可运行：

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m realsense_multi.client --camera head_d457 --seconds 5
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
```

## 2026-11-27 单相机部署记录

以下参数、`/camera/d457` 话题和 `d457-camera.service` 对应当时的部署。现用七设备配置已停用该服务，头部和底盘各自通过上方的程序读取。

文中的 `diagnostics/` 路径是运行工具时使用的本机输出目录。实机历史记录和现场影像保存在采集端，仓库提供源码、测试和复现实验的命令。

板端：`sunrise@192.168.1.135:/home/sunrise/d457_driver`。PC 入口：项目根目录的 `启动D457相机工作台.sh`。

PC 桌面和应用菜单也有 `D457 · S600 相机工作台` 入口，双击即可打开。相机朝向由实际安装决定，默认保留原始图像方向。

相机序列号为 `235422300386`，D457 在 USB 模式下报告为 D455。相机原固件 `5.17.3.10` 保持不变。本项目部署的是 SDK、Python 接口、ROS 2 驱动与调试工具，不是刷写相机固件。

### 当时的运行环境

S600 安装 ROS 2 Jazzy 相机驱动 `realsense2_camera 4.59.1`，Python 3.12 接口基于 `librealsense 2.59.1` 编译。SDK 与构建产物留在独立目录 `sdk/`、`build-sdk/` 和 `vendor/`。

实际运行使用 ROS 软件包提供的原生 V4L2/HID 库，Python 绑定使用同版本 ABI。`env.sh` 已固定库搜索顺序；独立编译的 RSUSB 库仅保留构建产物，不作为默认运行库。S600 自带的 `hid-sensor-accel-3d`、`hid-sensor-gyro-3d`、`hid-sensor-custom` 模块已写入 `/etc/modules-load.d/d457-sensors.conf`，随系统启动加载。

```bash
# S600 本机；设定 Python 与 ROS 运行环境
source /home/sunrise/d457_driver/d457_camera/env.sh

# 查看旧服务留存的日志
journalctl -u d457-camera -n 50 --no-pager
```

当时的单相机服务配置为随 S600 开机启动。板端发布者不依赖 PC 界面，关闭上位机仅关闭远程订阅。`ready.py` 检查实际 USB 3 链路，480 Mb/s 或相机未接入时等待，避免将不支持的 RGB 60 FPS 档位静默降档。

PC 通过 OpenSSH 接收预览和状态，不依赖 PC 与 S600 的 ROS 发行版一致。没有保存 SSH 密码；使用现有连接或用户自己的 SSH 密钥。会话过期时在 PC 终端登录：

```bash
ssh -M -S /tmp/d457_s600_control -o ControlPersist=4h \
  -o StrictHostKeyChecking=yes -fN sunrise@192.168.1.135
```

### 单相机配置的输出

默认命名空间 `/camera/d457`，节点 `/camera/d457`，`ROS_DOMAIN_ID=99`，ROS 发现限定 S600 本机。其他内部节点应使用相同环境。PC 通过 SSH 访问。

| 数据 | 话题 | 配置 |
|---|---|---|
| RGB | `/camera/d457/color/image_raw` | 640×480，RGB8，60 FPS |
| 深度 | `/camera/d457/depth/image_rect_raw` | 640×480，16UC1，30 FPS，毫米 |
| 左 / 右红外 | `/camera/d457/infra1/image_rect_raw`、`infra2/image_rect_raw` | 640×480，mono8，30 FPS |
| 对齐深度 | `/camera/d457/aligned_depth_to_color/image_raw` | 对齐到 RGB，16UC1，毫米 |
| 彩色点云 | `/camera/d457/depth/color/points` | PointCloud2，XYZ 米，RGB |
| 陀螺仪 | `/camera/d457/gyro/sample` | 200 Hz，rad/s |
| 加速度计 | `/camera/d457/accel/sample` | 100 Hz，m/s² |
| 合并 IMU | `/camera/d457/imu` | 插值合并，非姿态融合 |
| 相机内参 | 各图像流 `/camera_info` | 分辨率、畸变与投影矩阵 |
| 元数据、IMU 标定、外参 | 各流 `/metadata`、`/imu_info`、`/extrinsics/*` | 以设备实际发布内容为准 |
| TF 与诊断 | `/tf_static`、`/diagnostics` | 坐标变换、频率、可用温度等 |

上述是配置值，实际输出频率以实时计数和验收报告为准。光学坐标为 X 向右、Y 向下、Z 向前。D457 的 IMU 提供加速度和角速度，不提供 GPS、磁力计或绝对位置；合并 IMU 不等于融合后的姿态。

本机 ARM64 SDK 将点云滤波器命名为 `Pointcloud (NEON)`，因此启动文件使用 `pointcloud__neon_.enable` 等参数。常见示例中的 `pointcloud.enable` 在这套二进制包中不会启用点云。

当前相机驱动报告 `IMU Calibration is not available`，使用默认 IMU 内外参。角速度和加速度已能实测输出，默认标定不能当成已完成的精密标定；工作台 IMU 页会显示提示。图像标定、各流元数据与温度按设备实际返回值展示。

```bash
source /home/sunrise/d457_driver/d457_camera/env.sh
ros2 topic list
ros2 topic hz /camera/d457/color/image_raw
ros2 topic echo /camera/d457/gyro/sample --once
ros2 param list /camera/d457
```

### 单相机配置的 Python 调用

已有相机服务运行时，使用 ROS 订阅接口共享数据，避免第二个程序争抢相机：

```python
import rclpy
from d457_camera.client import D457Client

rclpy.init()
camera = D457Client()
try:
    while rclpy.ok():
        latest = camera.poll(0.1)
        if "color/image_raw" in latest:
            rgb = camera.image()  # uint8 H×W×3，RGB 通道顺序
        if "depth/image_rect_raw" in latest:
            depth_mm = camera.image("depth/image_rect_raw")
        # latest 中保留原始 ROS 消息、时间戳、IMU、内参和 PointCloud2。
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

快速运行订阅示例：`python3 -m d457_camera.client`。需要直接使用官方 SDK 时，先停止相机服务，再在同一环境 `import pyrealsense2 as rs`。独占 SDK 程序结束后可重新启动服务。

### 单相机工作台

- 图像总览：RGB、深度、左右红外；鼠标移到深度图上读取米制距离。
- 3D 点云：旋转、平移、缩放、复位，显示光学坐标轴。
- 对齐深度：与 RGB 对齐的深度画面。
- IMU：按消息时间戳绘制三轴角速度、三轴加速度。
- 设备信息：完整能力清单、各档位标定、运行元数据、诊断、温度和 TF。SDK 选项是启动前读取的快照；实时参数单独显示。
- 参数调试：读取 ROS 参数描述与范围，可编辑可写参数，选择保存为板端启动参数。修改档位后重启采集。
- 运行日志：连接和控制回执，以及相机节点发布的 ROS 日志；完整 SDK 启动日志可用 `sudo journalctl -u d457-camera` 查看。
- 快照：PNG 图像、保留 16 位深度、抽样彩色 PLY、完整状态 JSON。默认输出到 PC 项目的 `diagnostics/d457/snapshots/`。

网络预览默认 10 FPS、点云最多 18000 点且约 5 FPS。RGB/红外预览使用 JPEG，深度使用无损 PNG。预览限频、抽点和网络拥塞丢弃仅作用于调试通道；板端 ROS 保留驱动输出。上方频率卡片显示板端订阅计数，不把网络预览帧率冒充相机采集帧率。数据过期会明确标记。

### 单相机版本的验证与源码

```bash
# PC：协议、大小端、行填充、深度数据与点云布局验证
python3 -m pytest -q tests/test_d457_wire.py

# PC：验证真实相机的 ROS/SSH 输出，保存可核对的报告
OPENBLAS_NUM_THREADS=1 python3 -m d457_camera.verify --duration 30
```

`wire.py` 负责有界传输与 ROS 数据布局；`bridge.py` 在 S600 订阅；`transport.py` 在 PC 管理 SSH；`app.py` 为原生 Qt 界面；`client.py` 是板端 Python 订阅入口。`probe.py` 枚举 SDK 能力，`camera.yaml` 保存启动参数。

2026-11-27 实机验收：重启服务后，30 秒 SSH 验证通过全部五路图像、彩色点云、IMU 和 182 个参数；最后两秒订阅计数约 RGB 60.01、深度 29.86、点云 29.91、陀螺仪 196.88、加速度 102.12 Hz。驱动十秒诊断窗口约 RGB 59.80、陀螺仪 200.40 Hz，订阅计数会有少量调度抖动。报告位于 PC 的 `diagnostics/d457/remote_validation_all_streams.json`。S600 本机 Python 共享订阅也已通过图像类型和点云读取检查。已验证服务重启；没有为测试而重启整台 S600。

PC 原生界面已验证五路图像、点云鼠标旋转、IMU 曲线、默认标定提示、参数保存回执和 ROS 日志显示。快照已检查 RGB/红外为 8 位、两路深度为 16 位，PLY 保留 XYZ 米制坐标与 RGB。对应记录为 `diagnostics/d457/gui_validation.json`，截图和快照位于同目录下。

在 PC 仓库根目录运行 `python3 -m tools.deploy_s600_sensors` 更新七设备软件。该命令会保留板端已保存的 `d457_camera/camera.yaml`。

官方依据：[RealSense ROS 驱动](https://github.com/realsenseai/realsense-ros/tree/4.59.1)、[RealSense SDK](https://github.com/realsenseai/librealsense/tree/v2.59.1)、[S600 接口说明](https://d-robotics.github.io/rdk_s_doc/01_Quick_start/01_hardware_introduction/02_rdk_s600/01_rdk_s600_kit/)。
