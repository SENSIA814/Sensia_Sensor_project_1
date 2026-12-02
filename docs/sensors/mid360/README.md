# Livox MID360 · 激光雷达与内置 IMU

S600 的 `mid360-lidar.service` 在专用以太网上接收 MID360 的点包、状态包和惯性数据。板端节点 `/mid360_driver` 发布带逐点时间的完整点云、雷达内置 IMU 和链路诊断。PC 工作台通过 SSH 预览抽样后的点云，板端算法可以同时订阅完整点云。

[七设备索引](../README.md) · [板端 ROS 2 图快照](../ros2-graph.json) · [板端接入手册](../../S600_BOARD_API.md) · [UDP 协议、原始采集与 RViz](../../../mid360_lidar/README.md)

## 从工作台或 S600 读取

在 **PC 工程目录**运行 `./启动S600传感器工作台.sh`，选择「MID360 · 雷达」。可旋转、切换俯视、按高度或回波强度着色，并保存当前预览的点云与雷达 IMU 快照。

在 **S600 终端**加载与服务相同的环境。下面的 `echo` 读取一条消息中的指定字段，避免把整个点云打印到终端。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active mid360-lidar.service
ros2 node info /mid360_driver
ros2 topic echo /mid360/points sensor_msgs/msg/PointCloud2 --field fields --once --qos-reliability best_effort
ros2 topic echo /mid360/imu sensor_msgs/msg/Imu --field angular_velocity --once --qos-reliability best_effort
ros2 topic info /mid360/points --verbose
```

## ROS 2 全部设备话题

以下三个话题的名称、类型和发布者已于 2026-12-03 在 S600 ROS 图中核对，发布者均为 `/mid360_driver`。数据使用 ROS SensorData QoS（Keep Last 5、Best Effort、Volatile），诊断使用 Keep Last 10、Reliable、Volatile。应用通过参数服务读取节点配置，雷达采集的启停由 systemd 管理。

| 完整话题 | 消息类型 | 默认频率 | 读取内容 |
| --- | --- | --- | --- |
| `/mid360/points` | `sensor_msgs/msg/PointCloud2` | 10 Hz，按设备时间分批 | 坐标系 `mid360_link`。每点含 XYZ、反射强度、质量标记、帧内时间和设备时间。有效点数为 `width`，`height=1` |
| `/mid360/imu` | `sensor_msgs/msg/Imu` | 约 200 Hz，随硬件输入 | 坐标系 `mid360_imu`。三轴 `angular_velocity` 为 rad/s，`linear_acceleration` 为含重力响应的比力 m/s²。姿态不可用标志为 `orientation_covariance[0] == -1`，全零角速度和加速度协方差表示数值未知 |
| `/mid360/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz | `status[].name == "mid360/acquisition"`，状态级别、点云/IMU 新鲜度、UDP 和时间丢弃计数、运行配置与时钟信息 |

**点云帧率。** 默认 `publish_hz=10.0` 表示约每 0.1 秒设备时间发布一批。驱动支持 0.5–50 Hz 的软件分批范围。调高该值会缩短每批时间并改变每批点数，硬件的逐点采样和内置 IMU 按各自节奏工作。可用 `ros2 topic hz /mid360/points` 测量该订阅者的接收率。

### PointCloud2 字段与坐标

本项目输出小端格式，`point_step=40` 字节，`row_step=40 × width`，`is_dense=true`。下列偏移从每个点记录起始位置计算。默认 `drop_zero_points=true` 会滤掉 XYZ 同时为零的点。

| 字段 | 偏移（字节） | ROS 数据类型 | 含义 |
| --- | ---: | --- | --- |
| `x` | 0 | FLOAT32 | 雷达原生 X 坐标，m |
| `y` | 4 | FLOAT32 | 雷达原生 Y 坐标，m |
| `z` | 8 | FLOAT32 | 雷达原生 Z 坐标，m |
| `intensity` | 12 | FLOAT32 | 原始回波反射强度，保留 0–255 数值 |
| `tag` | 16 | UINT8 | 厂家原始点质量标记 |
| `offset_time` | 20 | UINT32 | 相对本批**第一个点包起始时间**的偏移，ns；过滤零点后首个保留点可能有非零偏移 |
| `time` | 24 | FLOAT32 | 同一偏移换算成秒 |
| `timestamp` | 32 | FLOAT64 | 逐点设备时基时间，秒 |

`header.stamp` 对应本批首个点包在所选 ROS 时基下的时间。要得到某一点的 ROS 时间，用 `header.stamp` 的整数纳秒值加 `offset_time`。默认 `timestamp_mode=host_aligned` 使用首个包的 S600 接收墙钟与设备时间之差建立共享偏移，点云和 IMU 共用该偏移。硬件已与 S600 建立 PTP/GPS 同步时才适用 `sensor` 模式。驱动直接发布设备坐标，车体安装变换由机器人的标定/TF 发布方提供。

## Python 通过 ROS 2 读取

先在 S600 加载环境，再执行下面代码。示例只订阅点云和雷达 IMU，打印一个有效批次的真实点数、首点坐标与 ROS 时间。IMU 是同一设备最近一条消息，精确配准应使用消息时间戳。

```bash
python3 - <<'PY'
import time
import rclpy
from s600_sensors.client import Mid360Client

rclpy.init()
node = Mid360Client(selected=("points", "imu"))
try:
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        node.poll(0.05)
        if not (node.fresh("points") and node.fresh("imu")):
            continue
        cloud = node.latest["points"]
        records = node.points()
        if len(records) == 0:
            continue
        p = records[0]
        stamp = cloud.header.stamp
        first_ns = stamp.sec * 1_000_000_000 + stamp.nanosec + int(p["offset_time"])
        gyro = node.latest["imu"].angular_velocity
        print(cloud.header.frame_id, len(records), float(p["x"]), float(p["y"]), float(p["z"]), first_ns)
        print("gyro rad/s:", gyro.x, gyro.y, gyro.z)
        break
    else:
        raise TimeoutError("8 秒内未收到有效点云和雷达 IMU")
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

| Python 入口 | 契约 |
| --- | --- |
| `Mid360Client(namespace="/mid360", selected=None)` | `selected` 可选 `points`、`imu`、`diagnostics`。缺省订阅三路，空元组关闭设备订阅。自定义命名空间需与 ROS remap 对应 |
| `points()` | 对最近一次 `PointCloud2` 进行结构化解码，返回一维 NumPy 数组副本，保留字段名、字段类型与逐点时间。可通过 `records["x"]`、`records["tag"]` 等做批处理。首次收帧前调用会触发 `KeyError`，截断的数据或无效行宽会触发 `ValueError` |
| `poll(timeout=.05)`、`latest[key]` | `poll` 驱动一次回调，返回已接收的最新消息字典的浅拷贝。最新点云、原始 IMU 和诊断分别在以上三个键下 |
| `age(key)`、`fresh(key, max_age=.5)` | 按本客户端接收时刻判断年龄（秒）和新鲜度，首次到达前分别为 `None` 和 `False` |
| `rates()`、`sequences`、`received`、`times` | `rates()[key]` 返回 `hz`（最近 2 秒窗口）、`count`（累计）、`age`（秒）。其他属性按键保存计数、最近接收单调时刻和有界到达历史 |
| `destroy_node()` | 释放该客户端的订阅。使用独立客户端时先 `rclpy.init()`，结束后由调用者关闭上下文。有既有 executor 的程序可把该节点加入 executor |
| `SensorSuite(cameras=(), camera_streams=...)` | `suite.lidar` 是上述雷达客户端，`suite.imu` 为独立的 N300 客户端。缺省订阅两台设备；传入相机选择器时 `suite.cameras[alias]` 可取相机数据。重复相机选择器会触发 `ValueError` |

MID360 的三个话题均是结构化 ROS 消息。诊断详情可遍历 `node.latest["diagnostics"].status` 中的 `values`；每项用 `json.loads(item.value)` 解码。客户端基类的 `json()` 面向 `std_msgs/msg/String`，MID360 的消息请直接按字段读取。

```python
import time
from s600_sensors.client import SensorSuite

with SensorSuite() as suite:
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        suite.spin_once(timeout=0.05)
        if suite.lidar.fresh("points"):
            records = suite.lidar.points()
            print(records.dtype.names, records.shape)
            break
    else:
        raise TimeoutError("等待 MID360 点云超时")
```

`SensorSuite.spin_once(timeout=.02)` 由同一线程驱动自己的 executor，返回 `None`。退出 `with` 或显式 `close()` 释放节点；重复关闭安全，只有它自行初始化的 rclpy 上下文才会由它关闭。

## 采集配置、服务和诊断

| `/mid360_driver` 参数 | 默认或集成配置 | 用途 |
| --- | --- | --- |
| `lidar_ip`、`host_ip` | 以本机 `sensor_config/mid360.yaml` 为准 | 分别是雷达单播 IPv4 和 S600 专用有线口接收 IPv4。PC 预览使用 SSH 到 S600 的地址 |
| `frame_id`、`imu_frame_id` | `mid360_link`、`mid360_imu` | 各消息的 `header.frame_id` |
| `publish_hz` | 10.0，范围 0.5–50 Hz | 点云软件分批频率 |
| `drop_zero_points` | `true` | 去除 XYZ 全零回波 |
| `timestamp_mode` | `host_aligned` 或 `sensor`，缺省前者 | `sensor` 要求 `time_type` 为 1 或 2，且与 S600 UTC 墙钟差不超过 60 秒 |
| `queue_capacity` | 512，范围 16–8192 | 工作线程与 ROS 发布之间的包队列，溢出时丢新包并计数 |
| `configure_lidar` | `true` | 启动时读取并保存雷达运行参数，写入数据端点、格式与采样状态并检查回读 |
| `allow_zero_point_crc` | 核心默认 `false`，本项目集成 YAML 为 `true` | 适配会返回零 CRC 的点包，单独累计 `point_packets_without_crc`。错误的非零点包 CRC 与错误 IMU CRC 仍会被拒收 |
| `use_sim_time` | `false` | 硬件采集使用现场时间 |

`ros2 param list /mid360_driver`、`ros2 param get /mid360_driver publish_hz` 可检查生效参数。持久配置位于 `~/s600_sensors/sensor_config/mid360.yaml` 的 `mid360_driver.ros__parameters`。工作台可保存 `publish_hz`、`drop_zero_points` 并重启该服务。服务启动前会按部署配置恢复专用网口地址和雷达主机路由。

```bash
systemctl show mid360-lidar.service -p Id -p ActiveState -p MainPID -p NRestarts
journalctl -u mid360-lidar.service --since "10 minutes ago" --no-pager
ros2 topic echo /mid360/diagnostics diagnostic_msgs/msg/DiagnosticArray --once
```

关注 `point_age_s`、`imu_age_s` 及同次启动内 `invalid_packets`、`socket_drops`、`queue_drops`、`stale_drops`、`time_drops` 的增量。`counter_discontinuities` 包括包序号跳变或重排。`point_packets_without_crc` 是显式兼容接收的点包数；采用该固件时可看到与之对应的 WARN。节点正常发布点云的依据是收到新消息和计数前进，单独的服务状态只表明进程存活。

**诊断字典。** `status[].values[]` 还提供 `point_packets`、`points`、`imu_packets`、`imu_samples`、`foreign_packets`、`timestamp_reversals`、`queue_depth`、`clouds_published`、`imu_published`、`timestamp_mode`、`clock_generation`、`clock_offset_ns`、`last_error`、`error`。其中 `config` 给出 UDP 地址和端口，`parameters` 为已读的设备协议参数（十六进制键值），`options` 为本次启动的 ROS 采集配置。

**用 Python 查询服务。** `s600_sensors.control.run("mid360", "status")` 和 `run("mid360", "logs")` 返回含 `sensor`、`action`、`ok`、`message` 的字典。同一 API 的 `start`、`stop`、`restart` 操作对应 systemd 动作。配置白名单可用 `s600_sensors.configuration.validate("mid360", {"publish_hz": 10.0, "drop_zero_points": True})` 做只读校验，非法键或值会触发 `ValueError`。维护时用同模块的 `save(sensor, changes)` 备份并写入 YAML，随后重启相应服务才会加载新值。

### ROS 2 通用话题与节点服务

除上表的设备数据外，Jazzy 节点也发布以下两个全局话题。它们由多节点共用，接收者可按日志的 `name` 或参数事件的 `node` 区分来源。

| 完整话题 | 类型 | 发布策略 |
| --- | --- | --- |
| `/rosout` | `rcl_interfaces/msg/Log` | 有日志时发布，Reliable / Transient Local |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | 参数事件发生时发布，Reliable / Volatile |

参数与类型查询服务可通过标准 rclpy 服务客户端调用。`start_type_description_service` 控制 Jazzy 的类型描述服务。节点运行时会拒绝对前述启动采集参数的修改。

| 完整服务名 | ROS 类型 | 操作 |
| --- | --- | --- |
| `/mid360_driver/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` | 读取参数描述与约束 |
| `/mid360_driver/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` | 查询参数类型 |
| `/mid360_driver/get_parameters` | `rcl_interfaces/srv/GetParameters` | 读取当前值 |
| `/mid360_driver/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` | 查询 ROS 接口类型描述 |
| `/mid360_driver/list_parameters` | `rcl_interfaces/srv/ListParameters` | 按名前缀列参数 |
| `/mid360_driver/set_parameters` | `rcl_interfaces/srv/SetParameters` | 逐项尝试设置参数 |
| `/mid360_driver/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 整体尝试设置一组参数 |

本次实机的消息字段、节点订阅和参数名称可在图快照中按节点检索。[完整 ROS 图与字段定义](../ros2-graph.json)

## 无 ROS 的独占驱动

在维护窗口停止 `mid360-lidar.service` 并保留雷达专用网口地址/路由后，可使用 `mid360_lidar.driver` 直接收包。S600 的被动订阅者应使用前文的 ROS 客户端以和工作台共用常驻采集。[完整直接采集示例](../../board/IMU-LIDAR.md#无-ros-直接采集)

| Python 入口 | 输入和结果 |
| --- | --- |
| `discover(interface=None, timeout=2., source_ip=...)` | 通过所选网口发现设备，返回设备字典列表。省略 source_ip 时使用通配绑定地址 |
| `Config(lidar_ip, host_ip, ...)`、`Driver(config).open()` | 指定单播 IPv4 和本机端口。设备端命令端口与本机命令、状态、点云及 IMU 接收端口采用驱动的协议默认值。地址或端口非法会抛出 `ValueError`，端口已被占用时会出现绑定错误 |
| `request(command, payload, timeout=.7, retries=3)`、`query(keys)` | 前者返回应答 `bytes`，耗尽重试抛出 `TimeoutError`；后者返回参数键到原始字节的字典 |
| `set_parameters(values)`、`configure()` | 写设备参数或完成采集配置，错误应答会触发 `ProtocolError`。正常 `close()` 会尝试恢复 `configure()` 保存的设置并释放端口 |
| `poll(timeout=.1)`、`status()` | `poll` 返回一批 `(kind, value)`。当 `kind` 为 `point` 或 `imu`，值为 `DataPacket`；`status` 表示参数字典。空批次表示本次无数据。驱动的 `status()` 汇总端口、包计数、年龄和最近错误 |
| `packet.points()`、`packet.imu()`、`decode_points(packet)` | 前两者分别逐点给出 `(x_m, y_m, z_m, intensity, tag, device_time_ns)`，或逐样本给出 `(gyro_rad_s, specific_force_m_s2)`。向量化的 `mid360_lidar.points.decode_points` 返回 XYZ、强度、tag 和相对**包首**的 ns 偏移四组数组 |

[订阅客户端](../../../s600_sensors/client.py) · [PointCloud2 解码](../../../s600_sensors/cloud.py) · [ROS 发布节点](../../../mid360_lidar/ros_node.py) · [消息构造与时钟映射](../../../mid360_lidar/ros_support.py)

## 工作台实机画面

正式压测结束后打开的 MID360 实机点云页面，可在工作台旋转视角检查扫描覆盖。

[![正式压测结束后打开的 MID360 实机点云页面，可在工作台旋转视角检查扫描覆盖。](../../../assets/ui/20261203-stress/pc-mid360.webp)](../../../assets/ui/20261203-stress/pc-mid360.webp)
