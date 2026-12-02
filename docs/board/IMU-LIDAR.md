# S600 板端参考 · N300 PRO 与 Livox MID360

板端应用通过 ROS 2 或 Python 客户端读取两个常驻服务。N300 串口采集与 ESKF 姿态估计在 S600 上独立运行。MID360 同时输出完整点云和自己的惯性测量值。两台设备各有自己的 IMU、坐标系和时钟。

## 先看数据

在 S600 的终端加载与服务相同的 Jazzy 环境。统一板端入口为 `~/s600_sensors`，ROS 域为 99。以下命令只读，`hz` 运行到按 Ctrl+C 为止。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active n300-imu.service mid360-lidar.service
ros2 node info /n300_driver
ros2 node info /n300_eskf
ros2 node info /mid360_driver
ros2 topic echo /n300/imu --once --qos-reliability best_effort
ros2 topic echo /mid360/points --field fields --once --qos-reliability best_effort
ros2 topic hz /mid360/points
```

`systemctl is-active` 检查进程状态。要确认传感器确实产生了新样本，还要看消息时间戳、订阅接收频率和诊断计数。点云全速订阅会增加 CPU 与反序列化开销。

## N300 原始量与姿态

下表为默认话题和配置下的目标频率。数据发布使用 Best Effort、Volatile。两个诊断话题使用 Reliable、队列深度 10。

| ROS 话题 | 消息类型 | 频率 | 读数与单位 |
|---|---|---|---|
| `/n300/imu_raw` | `sensor_msgs/msg/Imu` | 500 Hz | 陀螺角速度 rad/s，含重力响应的比力 m/s²。姿态不可用 |
| `/n300/imu` | `sensor_msgs/msg/Imu` | 500 Hz | 同一组角速度与比力，加上板端 ESKF 姿态。看 `orientation_covariance[0]` 判定有效性 |
| `/n300/mag` | `sensor_msgs/msg/MagneticField` | 500 Hz | XYZ 磁场，单位 T |
| `/n300/temperature` | `sensor_msgs/msg/Temperature` | 约 5 Hz | 温度，°C |
| `/n300/pressure` | `sensor_msgs/msg/FluidPressure` | 约 5 Hz | 压强，Pa |
| `/n300/raw` | `std_msgs/msg/String` | 有订阅时 500 Hz | 单个完整 HI91 样本的 JSON，包含原始十六进制帧 |
| `/n300/sample` | `std_msgs/msg/String` | 默认 50 Hz | 含原始量、姿态有效性、相对姿态、去重力加速度、偏置和滤波状态的 JSON |
| `/n300/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz | 串口、协议、队列和时钟状态 |
| `/n300/filter_diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz | ESKF 输入质量、初始化状态及计算后端 |
| `/n300/raw_binary` | `std_msgs/msg/UInt8MultiArray` | 500 Hz | 驱动到滤波节点的内部传输。格式版本为 N3B1，使用 `n300_imu.binary.decode(msg.data)` 解包 |

`raw` 中的 `acc_g`、`gyro_deg_s`、`mag_ut` 分别使用 g、°/s、µT。`acc_m_s2` 与 `gyro_rad_s` 是换算后的 SI 量。`device_rpy_deg`、`device_quat_wxyz` 为设备自身输出的姿态参考。`sample` 中的 `quat_wxyz` 和 `rpy_deg` 则来自板端 ESKF。读取 `sample` 时先检查 `ready`，初始化期间姿态和去重力加速度可以是 `null`。JSON 的四元数数组顺序是 **w、x、y、z**，ROS 消息请按 `.orientation.x/y/z/w` 等具名字段取值。

| JSON 字段 | 适用话题及含义 |
|---|---|
| `temperature_c`、`pressure_pa`、`pps_sync_stamp`、`frame_hex` | 两话题均包含温度 °C、压强 Pa、设备原始 PPS 字段、原始帧（十六进制字符串） |
| `device_time_ms`、`frame_id`、`stamp_ns`、`receive_time_ns` | 前三项在两个话题中均可读。板端接收墙钟 `receive_time_ns` 仅由 `raw` 附带 |
| `type`、`elapsed_s`、`dt_s`、`rate_hz`、`time_resets`、`duplicates`、`samples_published` | `sample` 的消息标识、滤波累计时间与当前时间步长、估计采样率、时间复位及重复次数、已发布全速姿态样本数 |
| `calibration_progress`、`note`、`eskf_revision` | `sample` 的静置初始化进度（0–1）、状态说明与算法版本 |
| `acc_update`、`acc_nis`、`covariance_diag` | `sample` 的重力观测是否用于校正、归一化创新平方、六维误差状态协方差对角线（前三项 rad²，后三项 (rad/s)²） |
| `acc_correction_rad`、`acc_bias_correction_rad_s`、`acc_gravity_angle_component_rad`、`acc_gravity_bias_component_rad_s` | `sample` 的姿态与陀螺偏置校正向量，以及两者在重力轴上的分量 |

`n300_link_rfu` 的 X 向右、Y 向前、Z 向上。ESKF 四元数将传感器坐标旋转到启动时定义的重力对齐参考系，Yaw 表示相对启动方向的转角。需要去重力的数据时，从 `sample` 读取 `linear_acc_body_m_s2`（传感器系）或 `linear_acc_world_m_s2`（启动参考系）。`bias_rad_s` 是陀螺偏置。ROS Imu 的 `orientation_covariance[0] == -1` 表示没有有效姿态，未知协方差的全零矩阵不代表零误差。

`device_time_ms` 是 32 位设备毫秒计数，`receive_time_ns` 是板端接收墙钟，`stamp_ns` 是映射后的采样时间。第一帧锚定接收墙钟，后续按设备间隔外推，处理计数回绕、重复和复位。高频算法按消息时间戳积分，PC 到达时刻包含传输与绘图延迟。

**重置姿态**会影响所有 `/n300/imu` 与 `/n300/sample` 订阅者。先让设备静置，再执行以下服务调用，并继续静置至少两秒。Trigger 成功表示重置请求已经执行，待 `sample.ready` 变为 true 后才使用新姿态。原始串口采样在重置期间继续运行。

```bash
ros2 service call /n300/recalibrate std_srvs/srv/Trigger '{}'
ros2 topic echo /n300/sample --once --qos-reliability best_effort
```

## MID360 点云与内置 IMU

| ROS 话题 | 消息类型 | 频率与 QoS | 内容 |
|---|---|---|---|
| `/mid360/points` | `sensor_msgs/msg/PointCloud2` | 默认约 10 Hz，SensorData | 以设备时间分批的完整点云，默认为约 0.1 秒一个时间窗 |
| `/mid360/imu` | `sensor_msgs/msg/Imu` | 本台实测约 200 Hz，SensorData | 陀螺 rad/s、含重力响应的比力 m/s²，姿态字段不可用 |
| `/mid360/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz，Reliable，depth 10 | 点包和 IMU 新鲜度、链路质量、设备参数和时钟状态 |

点云 `frame_id=mid360_link`，IMU `frame_id=mid360_imu`。项目没有发布两者到 `base_link` 的实测安装外参。需要跨传感器融合时，调用方要提供标定变换和经过验证的时间基准。

| 点字段 | 类型 | 字节偏移 | 读取方式 |
|---|---|---:|---|
| `x,y,z` | float32 × 3 | 0、4、8 | 米，雷达坐标 |
| `intensity` | float32 | 12 | 原始反射强度 0–255 |
| `tag` | uint8 | 16 | 原始质量标签 |
| `offset_time` | uint32 | 20 | 相对原始批首的纳秒数 |
| `time` | float32 | 24 | 相同偏移，单位秒 |
| `timestamp` | float64 | 32 | 设备原始时间，秒。与 ROS 映射时间分开使用 |

点记录为小端、每点 40 字节，`height=1`，`row_step=40*width`。ROS 域内某点的采样时刻可用整数计算为 `header.stamp.sec * 10**9 + header.stamp.nanosec + offset_time`。默认滤除零距离点，所以第一个保留点的偏移可能大于零。各 UDP 包内的采样偏移按包跨度和采样数插值。`publish_hz` 调整的是点云分批时长，设置得越高，每批通常越小。

默认 `timestamp_mode=host_aligned`，点云和雷达内置 IMU 共用一次设备时钟到 S600 接收墙钟的偏移。该时间包含首包接收延迟。使用 `sensor` 模式需设备报告 PTP/GPS 时间类型且与主机墙钟相差不超过 60 秒。驱动丢弃同流小幅倒序包，遇到时钟类型变化或大幅时间倒退会重建映射、清空未发布的点云批次。

## Python 读取最新样本

在上述 S600 环境中执行。示例只订阅姿态摘要和雷达点云，最多等五秒。消息就绪后，打印加速度和首个有效点的距离。已有 ROS 进程可将这两个客户端加入自己的 executor。

```python
import math
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from s600_sensors.client import Mid360Client, N300Client

rclpy.init()
executor = SingleThreadedExecutor()
imu = N300Client(selected=("sample",))
lidar = Mid360Client(selected=("points",))
for node in (imu, lidar):
    executor.add_node(node)

try:
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if not (imu.fresh("sample") and lidar.fresh("points")):
            continue
        attitude = imu.json("sample")
        if not attitude["ready"]:
            continue
        points = lidar.points()
        if len(points):
            point = points[0]
            distance = math.sqrt(sum(float(point[k]) ** 2 for k in ("x", "y", "z")))
            print(attitude["linear_acc_body_m_s2"], "m/s²", distance, "m")
            break
    else:
        print("等待超时。检查话题、设备连接和 ESKF 静置初始化状态。")
finally:
    executor.shutdown()
    imu.destroy_node()
    lidar.destroy_node()
    rclpy.shutdown()
```

`latest[key]` 返回最新 ROS 消息，`sequences[key]` 是本客户端接收计数，`age(key)` 和 `fresh(key, max_age=.5)` 使用单调时钟计算距接收时间的秒数，`rates()` 提供近两秒频率、累计数和年龄。`Mid360Client.points()` 按 PointCloud2 的字段和步幅复制一份完整的结构化 NumPy 数组，有新消息时再调用。`SensorSuite(cameras=())` 提供管理 executor 的上下文管理器，默认订阅两个传感器所有公开数据话题，包括 500 Hz 原始 JSON。只需少数通道时可用上述 `selected` 参数减少处理量。最新缓存适合状态读取，需要逐样本处理时应使用独立 ROS 回调。

## 参数与持久配置

```bash
ros2 param list /n300_driver
ros2 param get /n300_eskf input_transport
ros2 param get /mid360_driver timestamp_mode
ros2 topic info /mid360/points --verbose
```

| 节点 | 启动设置 | 值及影响 |
|---|---|---|
| `/n300_driver` | `device`、`baud`、`frame_id` | 使用实际串口 by-id，部署配置为 921600 / 8N1、`n300_link_rfu` |
| `/n300_driver` | `queue_capacity`、`preview_hz` | 默认 2000 个串口样本，允许 16–10000。姿态摘要默认 50 Hz，可设 1–100 Hz，ESKF 仍按全速输入积分 |
| `/n300_eskf` | `preview_hz`、`input_transport` | 常驻驱动启动滤波子进程时传入预览频率。默认输入为 `binary`，独立滤波节点也支持 `json`。两项均为启动只读 |
| `/mid360_driver` | `lidar_ip`、`host_ip`、`frame_id`、`imu_frame_id` | 分别指定雷达、S600 专用网口接收地址和两个 ROS 坐标系名 |
| `/mid360_driver` | `publish_hz`、`drop_zero_points`、`queue_capacity` | 本项目允许的点云分批发布频率为 0.5–50 Hz，默认 10 Hz。默认剔除零点。待处理包队列默认 512，允许 16–8192 |
| `/mid360_driver` | `timestamp_mode`、`configure_lidar`、`allow_zero_point_crc` | 默认主机锚定。集成配置在启动时配置雷达运行参数。本台固件需显式允许零点云 CRC，驱动类默认严格校验 |

持久文件为 `~/s600_sensors/sensor_config/n300.yaml`、`~/s600_sensors/sensor_config/mid360.yaml`，YAML 根键分别是 `n300_driver`、`mid360_driver`。首次安装从各包的 `config/` 初始化，后续保留现场文件。节点在启动时读取采集参数，运行中通过 `ros2 param set` 修改上述采集参数会被拒绝。上位机允许保存 N300 的 `preview_hz`、雷达的 `publish_hz` 和 `drop_zero_points`。保存会生成备份、原子替换配置，并重启对应服务，产生短时采集中断。两个驱动均要求 `use_sim_time=false`。

板端程序也能通过 `s600_sensors.configuration` 使用同一份参数白名单。下面第一条只检查候选值，不写文件。

```bash
python3 -c 'from s600_sensors.configuration import validate; print(validate("mid360", {"publish_hz": 10.0}))'
```

若要在维护时段**持久化并生效**，可运行下例。第一条备份并更新本机 YAML，第二条重启 MID360，雷达点云与雷达 IMU 都会短暂停发。N300 对应的调用为 `save("n300", {"preview_hz": 50.0})`，应用到 `n300-imu.service`。

```bash
python3 -c 'from s600_sensors.configuration import save; save("mid360", {"publish_hz": 10.0})' && \
  sudo systemctl restart mid360-lidar.service
```

## 服务管理与质量诊断

```bash
systemctl show n300-imu.service mid360-lidar.service -p Id -p ActiveState -p MainPID -p NRestarts
journalctl -u n300-imu.service -u mid360-lidar.service --since "10 minutes ago" --no-pager
ros2 topic echo /n300/diagnostics --once
ros2 topic echo /n300/filter_diagnostics --once
ros2 topic echo /mid360/diagnostics --once
python3 -m s600_sensors.verify --no-cameras --seconds 15 --output /tmp/imu-lidar-check.json
```

上述 Python 验收会临时订阅两个传感器的高频流，包括原始 JSON，并按当前项目默认频率和坐标系检查结果。若改变了频率或坐标系，请按实际配置解读检查结果。

| 现象 | 优先检查 |
|---|---|
| N300 原始话题缺样或过期 | `/n300/diagnostics` 看 `stats.crc_errors`、`missing_samples`、`queue_drops`、`stale_drops`、`timestamp_resets`、`age_s` |
| 原始量存在但姿态无效 | `/n300/filter_diagnostics` 看 `ready`、`missing_input_samples`、`stale_drops`、`time_resets`、`eskf_backend` 和 `backend_error`，确认设备有合格的静置窗口 |
| 雷达点云或 IMU 迟到 | `/mid360/diagnostics` 看 `point_age_s`、`imu_age_s`、`socket_drops`、`queue_drops`、`invalid_packets`、`time_drops`，并检查专用网口及路由 |
| 雷达持续 WARN | 对比一段时间内的增量。本台固件点包零 CRC 时 `point_packets_without_crc` 会增长，兼容模式接收并标记 WARN。非零错误 CRC 或错误 IMU CRC 仍被拒绝 |

诊断 `status[].values[]` 包含键和值，值使用 JSON 编码。累计值须比较同一次服务启动内的前后读数。N300 串口队列溢出会淘汰最旧样本，雷达队列满时计数并丢弃新到包。N300 串口读线程异常会通过 `poll()` 上报并结束节点。MID360 启动超过 8 秒后，若点包连续缺失超过 5 秒，也会退出并交由 systemd 在约 5 秒后重启。仅雷达 IMU 过期时，先检查诊断中的 `imu_age_s`。

首次安装两个常驻服务可在板端部署目录以拥有 SDK 的普通用户运行 `python3 -m s600_sensors.install_services`。安装器使用 `sudo -n` 写入 unit，并启动、启用开机采集。MID360 的启动前脚本恢复专用地址和主机路由，当前部署使用 eth1。已有服务的计划维护可用 `sudo systemctl restart n300-imu.service` 或 `sudo systemctl restart mid360-lidar.service` 分别重启。所有相应订阅者会经历间隙。ROS 节点为普通节点，这里使用 systemd 管理生命周期。`python3 -m s600_sensors.verify_lifecycle` 是会实际停启服务的集成测试，应放在可接受中断的维护窗口执行。

## 无 ROS 直接采集

直接驱动独占各自硬件。维护时先停止目标设备的常驻服务，结束后再启动它。若只需在运行中的系统读取数据，使用前面的 ROS 客户端。下面两个 Python 片段均从部署目录运行，使用服务的实际 YAML。

**N300**。先运行 `sudo systemctl stop n300-imu.service`。退出以下程序后运行 `sudo systemctl start n300-imu.service`，随后给 ESKF 留出静置初始化时间。

```python
from pathlib import Path
import time

import yaml
from n300_imu.driver import Driver

options = yaml.safe_load(Path("sensor_config/n300.yaml").read_text())["n300_driver"]["ros__parameters"]
with Driver(options["device"], options["baud"], options["queue_capacity"]) as driver:
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        batch = driver.poll(timeout=0.1)
        if batch:
            item = batch[0]
            print(item.sample.as_dict(), item.receive_time_ns, item.receive_monotonic_ns)
            break
    print(driver.status())
```

**MID360**。先运行 `sudo systemctl stop mid360-lidar.service`，确认专用接口地址和路由仍可用。程序结束后运行 `sudo systemctl start mid360-lidar.service`。

```python
from pathlib import Path
import time

import yaml
from mid360_lidar.driver import Config, Driver
from mid360_lidar.points import decode_points

options = yaml.safe_load(Path("sensor_config/mid360.yaml").read_text())["mid360_driver"]["ros__parameters"]
config = Config(options["lidar_ip"], options["host_ip"],
                allow_zero_point_crc=options["allow_zero_point_crc"])
driver = Driver(config)
try:
    driver.open()
    if options["configure_lidar"]:
        driver.configure()
    deadline = time.monotonic() + 5
    seen = set()
    while len(seen) < 2 and time.monotonic() < deadline:
        for kind, packet in driver.poll(timeout=0.1):
            if kind == "point" and kind not in seen:
                seen.add(kind)
                xyz_m, intensity, tag, offset_ns = decode_points(packet)
                print(len(xyz_m), "points")
            elif kind == "imu" and kind not in seen:
                seen.add(kind)
                angular_velocity_rad_s, acceleration_m_s2 = next(packet.imu())
                print(angular_velocity_rad_s, acceleration_m_s2)
finally:
    driver.close()
```

| 直接 Python 入口 | 能做什么 |
| --- | --- |
| `n300_imu.driver.Driver` | `open()` 启动后台串口接收，`poll(timeout, limit)` 返回一批带设备和接收时间的测量，`status()` 给出协议、时钟及队列计数。`close()` 停止并释放串口。可使用 `with`。 |
| `mid360_lidar.driver.discover(interface=...)` | 从选定网口广播发现雷达，返回设备信息。 |
| `mid360_lidar.driver.Driver` | `open()` 绑定 UDP 端口，`query(keys)` 读取协议参数，`set_parameters(values)` 写设备参数，`configure()` 保存并应用本次运行所需设置。`poll(timeout)` 返回点包、惯性包或状态，`status()` 汇总链路状态，`close()` 释放端口。 |

MID360 的 `poll()` 可返回 `("status", 参数字典)`。调用 `configure()` 会读取并保存旧运行参数，设置数据格式、接收端点、IMU 和采样模式，并读回确认。正常 `close()` 会尝试恢复之前的设置。强制结束进程或掉电无法执行该步骤。N300 的直接驱动只读串口，专门的 `n300_imu.configure` 命令才会改设备配置。

[板端接口总览](../S600_BOARD_API.md) · [工程首页](../../README.md) · [统一服务和 Python 接口](../../s600_sensors/README.md) · [N300 驱动和算法](../../n300_imu/README.md) · [MID360 协议与网络](../../mid360_lidar/README.md)
