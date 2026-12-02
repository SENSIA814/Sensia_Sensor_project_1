# N300 PRO · 车体惯导

N300 PRO 通过串口向 S600 发送 HI91 测量帧。`n300-imu.service` 运行两个 ROS 2 节点，`/n300_driver` 读取原始量，`/n300_eskf` 用误差状态卡尔曼滤波器（ESKF）估计启动相对姿态。需要角速度或比力时订阅 `/n300/imu_raw`，需要相对姿态时订阅 `/n300/imu`，需要去重力加速度时读 `/n300/sample`。

[七设备索引](../README.md) · [板端 ROS 2 图快照](../ros2-graph.json) · [板端接入手册](../../S600_BOARD_API.md) · [滤波算法与独立采集工具](../../../n300_imu/README.md)

## 从工作台或 S600 读取

在 **PC 工程目录**运行 `./启动S600传感器工作台.sh`，选择「N300 PRO · IMU」查看姿态、三轴角速度、加速度、去重力加速度和接收频率。独立设备使用 ROS 命名空间 `/n300/`。底盘相机的 BMI270 和 MID360 的内置 IMU 分别在各自设备的命名空间中。

在 **S600 终端**运行以下只读检查。默认 ROS 2 Jazzy 域为 99。PC 也可以通过 SSH 登录 S600 后运行。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active n300-imu.service
ros2 node info /n300_driver
ros2 node info /n300_eskf
ros2 topic echo /n300/imu_raw sensor_msgs/msg/Imu --field angular_velocity --once --qos-reliability best_effort
ros2 topic echo /n300/imu sensor_msgs/msg/Imu --field orientation_covariance --once --qos-reliability best_effort
ros2 topic info /n300/sample --verbose
```

## ROS 2 全部设备话题

以下 10 个话题的名称、类型和发布者已于 2026-12-03 在 S600 的 ROS 图中核对。表中频率是 500 Hz HI91 配置下的发布目标。所有发布者均使用 Volatile、Keep Last。表中深度为源码设定的发布队列长度。订阅标准数据时使用 Best Effort，诊断也可用 Reliable。

| 完整话题 | 消息类型 | 发布者 | 目标频率与 QoS | 读取内容 |
| --- | --- | --- | --- | --- |
| `/n300/imu_raw` | `sensor_msgs/msg/Imu` | `/n300_driver` | 500 Hz，Best Effort，128 | `angular_velocity.{x,y,z}` 为 rad/s，`linear_acceleration.{x,y,z}` 为含重力响应的比力 m/s²。姿态无效标志为 `orientation_covariance[0] == -1` |
| `/n300/imu` | `sensor_msgs/msg/Imu` | `/n300_eskf` | 500 Hz，Best Effort，128 | 同一组角速度与比力。ESKF 就绪后 `orientation.{x,y,z,w}` 给出相对姿态，姿态协方差全零表示数值未知。初始化阶段第一项为 −1 |
| `/n300/mag` | `sensor_msgs/msg/MagneticField` | `/n300_driver` | 500 Hz，Best Effort，128 | `magnetic_field.{x,y,z}`，单位 T |
| `/n300/temperature` | `sensor_msgs/msg/Temperature` | `/n300_driver` | 约 5 Hz，Best Effort，128 | `temperature`，单位 °C |
| `/n300/pressure` | `sensor_msgs/msg/FluidPressure` | `/n300_driver` | 约 5 Hz，Best Effort，128 | `fluid_pressure`，单位 Pa |
| `/n300/raw` | `std_msgs/msg/String` | `/n300_driver` | 有订阅者时 500 Hz，Best Effort，128 | `data` 是 HI91 原始量、接收时间和原始帧的 JSON |
| `/n300/raw_binary` | `std_msgs/msg/UInt8MultiArray` | `/n300_driver` | 500 Hz，Best Effort，128 | 驱动送往滤波器的 N3B1 二进制记录。Python 用 `n300_imu.binary.decode(msg.data)` |
| `/n300/sample` | `std_msgs/msg/String` | `/n300_eskf` | 默认 50 Hz，Best Effort，5 | `data` 是融合结果和同帧原始测量的 JSON。先读 `ready` |
| `/n300/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | `/n300_driver` | 1 Hz，Reliable，10 | `status[].name == "n300/acquisition"`，串口、协议、时钟、排队和发布计数 |
| `/n300/filter_diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | `/n300_eskf` | 1 Hz，Reliable，10 | `status[].name == "n300/eskf"`，输入新鲜度、初始化、滤波后端和缺样计数 |

**坐标与时间。** `n300_link_rfu` 为 X 向右、Y 向前、Z 向上。ESKF 四元数将机体向量转到启动参考世界系，Yaw 以静置初始化时的方向为参考。设备姿态、磁场均可单独读取；滤波使用陀螺与加速度计。本驱动由首个有效设备毫秒计数和 S600 接收墙钟建立时间映射，随后按设备时间递增。重复时间戳被忽略，32 位计数支持回绕，超过 100 ms 的跳变会重新锚定。需要跨传感器变换的应用应提供实测安装外参。

### 两种 JSON 的字段

`/n300/raw` 与 `/n300/sample` 共有下列测量字段。三轴字段遵循传感器轴顺序，JSON 四元数数组顺序为 **w、x、y、z**。

| 字段 | 含义 |
| --- | --- |
| `device_time_ms`、`pps_sync_stamp`、`stamp_ns`、`frame_id` | 设备毫秒计数、HI91 原始 PPS 字段、映射到 S600 的采样时间 ns、坐标系 |
| `temperature_c`、`pressure_pa` | 温度 °C、气压 Pa |
| `acc_g`、`acc_m_s2`、`gyro_deg_s`、`gyro_rad_s`、`mag_ut` | 三轴比力 g 与 m/s²，三轴角速度 °/s 与 rad/s，磁场 µT |
| `device_rpy_deg`、`device_quat_wxyz` | 设备自身输出的姿态参考，欧拉角 ° 与四元数 |
| `frame_hex` | 包含该测量的原始串口帧十六进制字符串 |

`raw` 单独提供 `receive_time_ns`，即 S600 接收墙钟时间。`sample` 还提供下列滤波字段。

| 字段 | 含义 |
| --- | --- |
| `type`、`ready`、`calibration_progress`、`note`、`eskf_revision` | 消息类别、姿态有效性、0–1 静置初始化进度、状态说明与算法版本 |
| `elapsed_s`、`dt_s`、`rate_hz`、`time_resets`、`duplicates`、`samples_published` | 滤波累计秒数、采样步长、估计输入频率、设备时间重置与重复数、全速姿态发布计数 |
| `quat_wxyz`、`rpy_deg` | 机体至启动参考世界系的姿态。欧拉角顺序为 roll、pitch、yaw，单位 ° |
| `linear_acc_body_m_s2`、`linear_acc_world_m_s2`、`bias_rad_s` | 分别为机体系、参考世界系去重力加速度以及机体系陀螺偏置 |
| `acc_update`、`acc_nis`、`covariance_diag` | 本步是否采用加速度观测、归一化创新平方、误差状态协方差对角线，前三维 rad²、后三维 (rad/s)² |
| `acc_correction_rad`、`acc_bias_correction_rad_s`、`acc_gravity_angle_component_rad`、`acc_gravity_bias_component_rad_s` | 加速度观测对姿态、偏置的校正向量和两者在重力轴上的分量 |

初始化时部分字段为 JSON `null`，姿态和去重力加速度须在 `ready == true` 后使用。需要完整 500 Hz 报文的程序选 `raw` 或 N3B1。二进制解码返回 `(Sample, stamp_ns, receive_time_ns, frame_id)`，不完整的记录或未知版本会抛出 `ValueError`。

## Python 通过 ROS 2 读取

先在 S600 加载前述环境，然后复制执行。此例仅订阅 `imu_raw` 和 `sample`，取到两种新消息后退出。程序输出的 `gyro` 来自全速原始消息，姿态来自最近的预览样本；要读取同一采样时刻的两者可直接取 `sample` 的 `gyro_rad_s` 和 `quat_wxyz`。

```bash
python3 - <<'PY'
import time
import rclpy
from s600_sensors.client import N300Client

rclpy.init()
node = N300Client(selected=("imu_raw", "sample"))
try:
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        node.poll(0.05)
        if node.fresh("imu_raw") and node.fresh("sample"):
            gyro = node.latest["imu_raw"].angular_velocity
            sample = node.json("sample")
            print("gyro rad/s:", gyro.x, gyro.y, gyro.z)
            print("ready:", sample["ready"], "q(wxyz):", sample["quat_wxyz"])
            break
    else:
        raise TimeoutError("8 秒内未同时收到 /n300/imu_raw 和 /n300/sample")
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
```

| Python 入口 | 契约 |
| --- | --- |
| `N300Client(namespace="/n300", selected=None)` | `selected` 使用上表话题的末段。缺省订阅 9 路，含全速 `raw`。项目客户端未封装 `raw_binary`，可用原生 rclpy 订阅其标准消息。空元组关闭该客户端的设备订阅。自定义命名空间需与节点的 ROS remap 对应 |
| `poll(timeout=.05)`、`latest[key]` | `poll` 最多等待指定秒数驱动一次回调，返回最新消息字典的浅拷贝。收到指定键前直接索引会触发 `KeyError`。现有 ROS 程序可将节点加入自己的 executor |
| `json(key="sample")` | 将 `raw` 或 `sample` 的 `String.data` 解析为字典。应先确认已接收该键；自行发布的非法 JSON 会触发 `JSONDecodeError` |
| `age(key)`、`fresh(key, max_age=.5)` | 基于客户端单调接收时钟返回消息年龄（秒）和新鲜度；尚未收到时分别为 `None`、`False` |
| `rates()`、`sequences`、`received`、`times` | `rates()[key]` 含最近 2 秒接收频率 `hz`、累计回调数 `count`、接收年龄 `age`。后三者分别按键保存累计数、最近接收单调时刻和有限长度的到达时间历史 |
| `destroy_node()` | 释放本客户端的 ROS 节点。由调用者初始化的 rclpy 上下文由调用者关闭 |
| `SensorSuite(cameras=(), camera_streams=...)` | `suite.imu` 提供同一个 `N300Client` API，`suite.lidar` 提供 `Mid360Client`；缺省同时订阅这两台设备。若指定相机别名，另通过 `suite.cameras[alias]` 读取。用 `with` 或 `close()` 释放资源，重复 `close()` 安全 |

```python
import time
from s600_sensors.client import SensorSuite

with SensorSuite() as suite:
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        suite.spin_once(timeout=0.05)
        if suite.imu.fresh("sample"):
            print(suite.imu.json()["linear_acc_body_m_s2"])
            break
    else:
        raise TimeoutError("等待 N300 样本超时")
```

组合客户端拥有自己的单线程 executor。用一个线程调用 `spin_once(timeout=.02)`，其返回值为 `None`。它只在自行建立 rclpy 上下文时关闭该上下文。重复的相机选择器会触发 `ValueError`。

### 直接用 rclpy 读取 N3B1

`N300Client(selected=("raw_binary",))` 的内置映射没有该键。要解包全速二进制记录，可用下面的原生订阅示例。这里将回调收到的四元组保存下来，读取一个样本后释放订阅。

```python
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt8MultiArray
from n300_imu.binary import decode

rclpy.init()
node = Node("read_one_n300_binary")
received = []

def on_message(message):
    received.append(decode(message.data))

try:
    node.create_subscription(UInt8MultiArray, "/n300/raw_binary", on_message, qos_profile_sensor_data)
    deadline = time.monotonic() + 8
    while not received and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not received:
        raise TimeoutError("等待 HI91 二进制消息超时")
    sample, stamp_ns, receive_ns, frame = received[0]
    print(frame, stamp_ns, receive_ns, sample.device_time_ms, sample.gyro_deg_s)
finally:
    node.destroy_node()
    rclpy.shutdown()
```

## 参数、校准和诊断

| 节点 | 参数 | 默认值及用途 |
| --- | --- | --- |
| `/n300_driver` | `device`、`baud` | 按现场 `sensor_config/n300.yaml` 绑定串口的 `/dev/serial/by-id/…` 路径，HI91 配置为 921600 baud、8N1 |
| `/n300_driver` | `frame_id`、`queue_capacity` | `n300_link_rfu`；接收队列默认容纳 2000 个样本，范围 16–10000，溢出时淘汰最旧样本 |
| `/n300_driver`、`/n300_eskf` | `preview_hz` | 默认 50.0，允许 1–100 Hz。前者启动滤波子进程时传入这个值，控制 `/n300/sample` 的发布节奏 |
| `/n300_eskf` | `input_transport` | 缺省 `binary`，订阅 `raw_binary`；独立启动滤波节点时也可选 `json`，改订阅 `raw` |
| `/n300_driver` | `use_sim_time` | 硬件采集要求 `false` |

`ros2 param list /n300_driver`、`ros2 param list /n300_eskf` 可列出本机参数，`ros2 param get /n300_driver preview_hz` 可读出当前目标。采集参数在服务启动时生效。持久设置位置为 `~/s600_sensors/sensor_config/n300.yaml` 的 `n300_driver.ros__parameters`。工作台可保存 `preview_hz` 并重启该服务。

**主动重新静置校准。** 调用 `ros2 service call /n300/recalibrate std_srvs/srv/Trigger '{}'` 会重置板端滤波器及相对航向。串口原始采集继续，设备需要再次静置至少 2 秒并满足静止判据，姿态在此期间失效。响应的 `success` 和 `message` 表示服务回执，姿态是否再次可用看 `sample.ready`。

**排查缺样。** 用 `journalctl -u n300-imu.service --since "10 minutes ago"` 查服务日志。采集诊断的 `stats.crc_errors`、`missing_samples`、`queue_drops`、`stale_drops` 和滤波诊断的 `missing_input_samples`、`stale_drops`、`duplicates` 都是计数，应比较同一服务实例内的增量。诊断数组的 `status[].values[]` 保存键值对，值为 JSON 编码文本。

**诊断字典。** `/n300/diagnostics` 还包含串口 `device`、`baud`、`device_commands_sent`，解析器 `stats`（字节数、帧数、有效样本、CRC/长度错误、丢弃字节、不支持的条目和非有限值），`queue_depth`、`age_s`、`error`，设备计时的 `clock_resets`、`duplicates` 与发布端 `timestamp_resets`，以及 `samples_published`、`binary_published`、`legacy_json_published`、`expected_rate_hz`、`timestamp_mode`、`frame_id`、`yaw_reference`、`algorithm_location`、`filter_pid`、`filter_transport`、`options`。滤波诊断的其余键为 `received`、`published`、`time_resets`、`ready`、`rate_hz`、`age_s`、`preview_hz`、`input_transport`、`eskf_revision`、`eskf_backend`、`backend_error`。

**用 Python 查询服务。** `s600_sensors.control.run("n300", "status")` 和 `run("n300", "logs")` 返回含 `sensor`、`action`、`ok`、`message` 的字典。同一 API 的 `start`、`stop`、`restart` 操作对应 systemd 动作。配置白名单可用 `s600_sensors.configuration.validate("n300", {"preview_hz": 50.0})` 做只读校验，非法键或值会触发 `ValueError`。维护时用同模块的 `save(sensor, changes)` 备份并写入 YAML，随后重启相应服务才会加载新值。

### ROS 2 通用话题与节点服务

除上表的设备数据外，Jazzy 节点也发布以下两个全局话题。它们由多节点共用，接收者可按日志的 `name` 或参数事件的 `node` 区分来源。

| 完整话题 | 类型 | 发布策略 |
| --- | --- | --- |
| `/rosout` | `rcl_interfaces/msg/Log` | 有日志时发布，Reliable / Transient Local |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | 参数事件发生时发布，Reliable / Volatile |

参数与类型查询服务可通过标准 rclpy 服务客户端调用。`start_type_description_service` 控制 Jazzy 的类型描述服务。节点运行时会拒绝对前述启动采集参数的修改。

| 采集节点完整服务名 | 滤波节点完整服务名 | ROS 类型 | 操作 |
| --- | --- | --- | --- |
| `/n300_driver/describe_parameters` | `/n300_eskf/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` | 读取参数描述与约束 |
| `/n300_driver/get_parameter_types` | `/n300_eskf/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` | 查询参数类型 |
| `/n300_driver/get_parameters` | `/n300_eskf/get_parameters` | `rcl_interfaces/srv/GetParameters` | 读取当前值 |
| `/n300_driver/get_type_description` | `/n300_eskf/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` | 查询 ROS 接口类型描述 |
| `/n300_driver/list_parameters` | `/n300_eskf/list_parameters` | `rcl_interfaces/srv/ListParameters` | 按名前缀列参数 |
| `/n300_driver/set_parameters` | `/n300_eskf/set_parameters` | `rcl_interfaces/srv/SetParameters` | 逐项尝试设置参数 |
| `/n300_driver/set_parameters_atomically` | `/n300_eskf/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 整体尝试设置一组参数 |

本次实机的消息字段、节点订阅和参数名称可在图快照中按节点检索。[完整 ROS 图与字段定义](../ros2-graph.json)

## 无 ROS 的独占驱动

仅在维护窗口停止 `n300-imu.service` 后，用 `n300_imu.driver.Driver(device, baud=921600, capacity=2000)` 直接打开串口。`open()` 返回驱动本身并启动接收线程，也可使用 `with Driver(...) as driver`。`poll(timeout=.02, limit=256)` 返回 `list[Measurement]`，等待超时返回空列表；每项包含 `sample`、`receive_time_ns`、`receive_monotonic_ns`，`sample.as_dict()` 给出原始量与 SI 单位。串口断连或连续 4 秒无有效 HI91 后，后续 `poll` 会抛出 `RuntimeError`。`status()` 返回队列、协议与设备计时统计，`close()` 释放串口。维护结束按原配置启动服务。[完整直接采集示例](../../board/IMU-LIDAR.md#无-ros-直接采集) · [订阅客户端源码](../../../s600_sensors/client.py) · [原始发布节点](../../../n300_imu/ros_node.py) · [ESKF 发布节点](../../../n300_imu/filter_node.py)

## 工作台实机画面

正式压测结束后打开的 N300 PRO 实机页面，展示姿态及三轴测量。

[![正式压测结束后打开的 N300 PRO 实机页面，展示姿态及三轴测量。](../../../assets/ui/20261203-stress/pc-n300.webp)](../../../assets/ui/20261203-stress/pc-n300.webp)
