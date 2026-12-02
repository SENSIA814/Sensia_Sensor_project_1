# OAK-D Pro 底盘相机

底盘相机的设备名为 `chassis_oak_d_pro`。板端采集服务为 `oak-camera@chassis_oak_d_pro.service`，通过注册表中的 MXID 打开 Luxonis OAK-D Pro，使用 DepthAI 2.30.0.0。服务运行时，可在 `status` 读取当前 USB 速度、板载 IMU 和进程 PID。首次探测得到的 EEPROM 产品名、板号和图像传感器型号保存在 `realsense_config/chassis_oak_d_pro/inventory.json`。

本车的 EEPROM 产品名为 **OAK-D Pro AF**，板号 DM9098。板端保存的目标为 RGB 60 fps、深度和双目灰度 30 fps。12 月 2 日 23:16 的 USB 3 SuperSpeed 采样达到了该档位。23:50 复核时运行状态为 USB 2 High-Speed，有效图像频率为 10 fps。当前连接看状态消息的 `device.usb_speed`，有效频率看 `active_config.rgb_fps` 和 `active_config.fps`。旧底盘 RealSense 已移到头部，头部话题继续使用 `/camera/head_d457/`。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m oak_camera.client --camera chassis_oak_d_pro --seconds 5
ros2 topic echo /camera/chassis_oak_d_pro/depth/image_rect_raw sensor_msgs/msg/Image --field encoding --once --qos-reliability best_effort
ros2 topic echo /camera/chassis_oak_d_pro/status --once --field data
ros2 param get /camera/chassis_oak_d_pro rgb_fps
ros2 param get /camera/chassis_oak_d_pro fps
ros2 topic hz /camera/chassis_oak_d_pro/color/image_raw
```

最后一条命令持续测量订阅者接收频率，按 Ctrl+C 退出。在 PC 的工程目录运行 `./启动S600传感器工作台.sh`，选择底盘 OAK-D Pro AF，即可查看同一台设备的实时预览。

## 本车验收

切换到 `chassis_oak_d_pro` 后，板端 15 秒采样测得 RGB 60.01 Hz、原生深度 30.01 Hz，九路采样流的停顿计数均为 0。ROS 2 读到 640 × 400、`16UC1` 的深度图，坐标系为 `chassis_oak_d_pro_depth_optical_frame`。PC 工作台也通过新名称显示了彩色、深度和双目灰度画面。

切换 RGB 60 fps 之前，2026-12-02 在 S600 上分别用 `CameraClient` 和 `SensorSuite` 连续订阅 8 秒。两组均收到约 30 Hz 的 RGB、原始深度、双目灰度、对齐深度及 XYZ 点云，BMI270 原始和合并惯性数据约 100–101 Hz。按安装位别名和按 MXID 选取均命中同一设备，内参、外参、静态 TF、编码和坐标系检查均通过。记录覆盖这两段采样窗口。

PC 工作台用 SSH 打开 OAK 图像、深度对齐、RGB 着色点云和 IMU 页面。板端 `depth/color/points` 提供 XYZ，PC 通过标定和采样时间匹配 RGB。在底盘仍使用 RGB 30 Hz 档位时，另一次 15 秒七设备验收通过，头部、胸部、底盘、左右腕主图接收速率依次约为 15、30、30、60、60 Hz。

## ROS 2 数据

在下表后缀前加 `/camera/chassis_oak_d_pro/`。图像、相机内参和惯性话题使用 Best Effort、Volatile QoS。每张图像的 `CameraInfo` 使用相同时间戳、尺寸和光学坐标系。设备时间经 DepthAI 对齐到 S600 单调时钟，再换算为 S600 的 ROS 墙钟时间。

| 后缀 | 内容 |
|---|---|
| `color/image_raw` | 640 × 360，`rgb8`，IMX378 彩色。RGB 镜头使用出厂标定的焦点位置（EEPROM 有此值时）。 |
| `infra1/image_rect_raw`、`infra2/image_rect_raw` | 640 × 400，`mono8`。左右 OV9282 的校正灰度影像。名称沿用原来工作台和 ROS 客户端。 |
| `depth/image_rect_raw` | 640 × 400，`16UC1`，右目校正光学系的 Z 深度，单位 mm，0 表示无效。 |
| `aligned_depth_to_color/image_raw` | 640 × 360，`16UC1`。OAK 的 ImageAlign 节点使用设备标定，将立体深度对齐至彩色图像。彩色和深度保留各自采样时间。 |
| `{color,depth,infra1,infra2,aligned_depth_to_color}/camera_info` | 相应图像的标定。双目输出已校正，原生深度与右目灰度共用光学系。 |
| `depth/color/points` | 仅有订阅者时生成。点字段为 `x,y,z`，单位 m。原生深度的有效像素反投影到右目校正光学系，X 向右、Y 向下、Z 向前。此兼容话题提供 XYZ，不携带 RGB 纹理；原客户端会为 XYZ 指定显示色。 |
| `gyro/sample`、`accel/sample`、`imu` | 有板载 IMU 时发布。前两者是独立硬件报告，分别为 rad/s 和含重力响应的比力 m/s²。组合消息使用陀螺采样时间，在相距不超过 30 ms 的两个加速度报告之间插值。没有姿态估计，`orientation_covariance[0] == -1`。 |
| `extrinsics/depth_to_color` | S600 安装了 `realsense2_camera_msgs` 时提供的兼容消息。旋转矩阵按列排列，平移为 m，将右目校正系的 XYZ 转换到彩色光学系。 |
| `status` | JSON 含 `online`、`device`、`capabilities`、`active_config`、各流 `frames`、距最近接收 `age_s`、图像序号缺口 `sequence_gaps` 和实际发布点云数 `clouds_published`。 |

`/tf_static` 提供相机内部的彩色及左右校正光学系变换。`chassis_oak_d_pro_link` 的原点取彩色光心；设备相对机器人本体的安装位姿需要单独测量。原始 IMU 使用 `chassis_oak_d_pro_imu_native_frame`，接口未提供已验证的 IMU 到相机安装变换。全局 `/diagnostics` 以注册的 MXID 区分相机。实机的深度和图像质量取决于距离、光线、纹理和表面材质。

上位机使用 PC 点云预览时会选取与深度时间差不超过 50 ms 的彩色帧，再根据上述外参投影取色。希望在板端获取带颜色数据的应用也可配对 `aligned_depth_to_color/image_raw` 和时间接近的 `color/image_raw`，对深度有效的同一像素读取 RGB；移动场景请收紧时间容差。板端的标准 XYZ 点云只在被订阅时计算。

## 启动配置

驱动从 `realsense_config/chassis_oak_d_pro/camera.yaml` 读取启动目标。新装默认 RGB 60 fps、双目和深度 30 fps。可分别设置 `rgb_fps`（1–60）和 `fps`（1–30）。只有 `fps` 的旧配置仍对所有图像使用同一速率。USB 2 链路下两者上限均为 10 fps。运行时可以从同名 ROS 参数和各流的 `status.profiles` 核对生效值。修改并保存此文件后，在维护时执行 `sudo systemctl restart oak-camera@chassis_oak_d_pro.service` 加载配置，底盘订阅者会短暂停收。

```yaml
ros__parameters:
  rgb_fps: 60
  fps: 30
```

直接调试时，先停止占用该 MXID 的相机服务，再运行 `python3 -m oak_camera.node --camera chassis_oak_d_pro`。日常读取可在服务运行期间通过已有 Python 客户端访问。

```python
import time
import rclpy
from oak_camera.client import CameraClient

rclpy.init()
camera = CameraClient("chassis_oak_d_pro", streams=("depth/image_rect_raw",))
try:
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        camera.poll(.1)
        if camera.fresh("depth/image_rect_raw"):
            depth_mm = camera.image("depth/image_rect_raw")
            print(depth_mm.shape, depth_mm.dtype)
            break
    else:
        print("五秒内尚未收到新深度帧")
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

校正与对齐依据 Luxonis 的设备内参、双目矫正旋转和相机间外参。[Luxonis 深度对齐示例](https://docs.luxonis.com/software/depthai/examples/rgb_depth_aligned) · [Luxonis 立体校正实现示例](https://github.com/luxonis/depthai-python/blob/main/examples/StereoDepth/stereo_depth_video.py)

## 在另一块已部署的 S600 上更换相机

先从 PC 运行项目部署器 `python3 -m tools.deploy_s600_sensors`。以下命令在 S600 的工程目录执行，安装 ARM64 Python 包和 OAK 的 USB 权限规则。首次探测需要相机尚未被采集服务占用。

```bash
cd ~/s600_sensors
python3 -m pip install --only-binary=:all: --no-deps --target "$PWD/sdk/oak-python" depthai==2.30.0.0
source s600_sensors/env.sh
python3 -m oak_camera.install_service
python3 -m oak_camera.probe
python3 -m realsense_multi.catalog
```

将探测得到的 OAK MXID 赋给 `OAK_MXID`，将登记在底盘位置的原 RealSense 模组序列号赋给 `OLD_CHASSIS_SERIAL`。下例适用于旧底盘相机已移至头部的安装。仅替换底盘时，去掉 `--move-chassis-to-head`。先预览映射，再加 `--apply` 执行同一命令。

```bash
python3 -m oak_camera.register --mxid "${OAK_MXID:?请设置 OAK MXID}" \
  --previous-serial "${OLD_CHASSIS_SERIAL:?请设置原底盘序列号}" --move-chassis-to-head --fps 30 --rgb-fps 60
```

迁移前会备份受影响安装位的配置与服务状态。仅替换底盘时等待底盘发出彩色图，使用 `--move-chassis-to-head` 时还会等待头部的彩色图。新服务名为 `oak-camera@chassis_oak_d_pro.service`。应用日常通过 ROS 或 Python 订阅，PC 可继续用 `./启动S600传感器工作台.sh` 查看同一批数据。

已在旧名称 `chassis_d457` 下运行 OAK 的板卡，只需用已登记的 MXID 迁移名称。先运行 `python3 -m oak_camera.register --mxid "$OAK_MXID"` 查看映射，再追加 `--apply`。迁移保留已保存的底盘配置，并切换到 `oak-camera@chassis_oak_d_pro.service`。订阅程序和 RViz 配置中的底盘话题及坐标系前缀需同步改为 `chassis_oak_d_pro`。
