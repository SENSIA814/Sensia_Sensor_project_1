# MID360：S600 Python 驱动、PC 点云与 ROS 2 接口

文中的 `diagnostics/` 路径是运行工具时使用的本机输出目录。实机历史记录和现场影像保存在采集端，仓库提供源码、测试和复现实验的命令。

## 从工作台和板端读取 MID360

PC 在仓库根目录运行 `./启动S600传感器工作台.sh`，打开 MID360 页面查看点云和内置 IMU。S600 的 `mid360-lidar.service` 独占雷达 UDP 端口，PC 和板端算法可同时订阅。[七设备板端 Python 和 ROS 2 接口](../s600_sensors/README.md#python-调用)

在已部署的 S600 上查看一批点云的坐标系和一帧内置 IMU：

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
ros2 topic echo /mid360/points sensor_msgs/msg/PointCloud2 --field header.frame_id --once --qos-reliability best_effort
ros2 topic echo /mid360/imu sensor_msgs/msg/Imu --field angular_velocity --once --qos-reliability best_effort
```

## UDP 直接采集与 ROS 发布

底层直接实现 Livox UDP 协议，使用 Python 标准库，不依赖 Livox SDK、ROS 或图形环境。PC 桌面界面通过 SSH 接收真实 UDP 数据，用 NumPy / PyQt5 显示点云。ROS 2 适配器在 S600 内直接调用同一个底层驱动，PC 关闭后仍可独立工作。

```text
MID360 ── Ethernet ── S600 Python Driver
                       ├─ 调试模式：二进制 SSH 流 → PC Qt 三维点云
                       └─ 集成模式：ROS 2 Node → points / imu / diagnostics
```

两种模式各自拥有雷达 UDP 端口，不能同时启动。需要从 GUI 切到 ROS 时，先点击 GUI 的“断开雷达”。同一个 ROS 发布节点可被多个算法同时订阅。

## 本次实机配置

| 项目 | 实测值 |
| --- | --- |
| PC → S600 SSH | `sunrise@192.168.1.135`，Wi-Fi |
| S600 系统 | ARM64，Python 3.12，ROS 2 Jazzy |
| 雷达接口 | `eth1` |
| MID360 示例 IP | `192.168.1.132` |
| 雷达固件 | `13.18.2.40` |
| S600 雷达接收 IP | `192.168.1.50/32`，位于 `eth1` |
| 专用路由 | `192.168.1.132/32 dev eth1 src 192.168.1.50` |
| S600 集成工程入口 | `~/s600_sensors` |

雷达和 Wi-Fi 都使用 192.168.1.x，所以只给雷达添加 `/32` 主机路由。保留 `eth1` 原来的 `192.168.127.10/24`、Wi-Fi 地址和默认路由。集成部署在 `mid360-lidar.service` 每次启动前读取 `sensor_config/mid360.yaml`，恢复雷达接收地址和专用路由。

## PC 独占 UDP 采集实验

在 S600 停止 `mid360-lidar.service` 后，可从 PC 项目根目录运行独立实验界面。关闭实验界面后在 S600 恢复该服务。

```bash
./启动MID360可视化.sh
```

脚本默认连接上表设备，开启本台固件所需的零点云 CRC 兼容选项。界面支持左键旋转、右键平移、滚轮缩放、俯视、按高度/强度/距离着色、显示范围、短时间点云积累和 PLY 快照。画面刷新约 10 Hz；默认积累 0.5 秒，最多绘制 120000 点。暂停只冻结显示，采集继续。显示过滤和抽点不改变 S600 的 UDP 接收或 ROS 输出。

停止数据超过 0.6 秒、SSH 断开或相对传输积压超过 0.6 秒，画面变灰并标记过期。侧栏在小屏幕上可滚动。相对积压是两端单调时钟差相对最小值的变化，不是硬件同步后的绝对网络延迟。

SSH 优先复用 `/tmp/mid360_s600_control`，也能复用原项目的 S600 会话。程序验证已知主机密钥，不保存密码。首次或会话失效时，在 PC 终端执行：

```bash
ssh -M -S /tmp/mid360_s600_control -o ControlPersist=3600 \
  -o StrictHostKeyChecking=yes -fN sunrise@192.168.1.135
```

如已有同名 socket，先用 `ssh -S /tmp/mid360_s600_control -O check sunrise@192.168.1.135` 检查。不要将失效 socket 误认为已登录。PC 所需依赖见 `requirements-pc.txt`，本次 PC 已具备。

## S600 网络检查与手动配置

以下命令在 **S600 SSH 终端**运行：

```bash
cd ~/s600_sensors
# 只读接口、路由与广播发现，不修改网络
python3 -m mid360_lidar.probe --interface eth1

# 查看拟添加的命令；已有正确配置时为空
python3 -m mid360_lidar.network
# 仅手动部署时，按上一步计划恢复本台雷达的接收地址和专用路由
sudo python3 -m mid360_lidar.network --apply

ip route get 192.168.1.132
```

更换网口或雷达时，使用 `--interface`、`--host-ip`、`--lidar-ip` 显式指定。脚本不会覆盖冲突的主机路由，也不会把 Wi-Fi 当作雷达网口。网络配置与采集独立，普通采集不需要 root。

## S600 独立发布 ROS 2

独立运行 ROS 节点前先在 S600 停止 `mid360-lidar.service`。退出手动节点后再恢复服务。

```bash
cd ~/s600_sensors
./mid360_lidar/run_ros2.sh
```

脚本默认 `ROS_DOMAIN_ID=99`、`ROS_LOCALHOST_ONLY=1`，与项目已有 S600 调试约定一致。同机算法使用相同 domain。需要其他设备直接订阅时，部署者可在启动前显式设置发现范围；PC 当前的 SSH 可视化不依赖 DDS 跨机发现。

也已提供标准 `ament_python` 包，可加入总装 colcon 工作区：

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
colcon build --base-paths mid360_lidar --packages-select mid360_lidar
source install/setup.bash
ros2 launch mid360_lidar mid360.launch.py
```

默认参数在 `config/mid360.yaml`。支持覆盖整个配置：

```bash
ros2 launch mid360_lidar mid360.launch.py params_file:=/absolute/path/robot_mid360.yaml
```

采集参数在启动时读取；运行中修改会被明确拒绝，需重启节点，防止只修改参数显示而实际网络仍使用旧值。实际硬件采集拒绝 `use_sim_time=true`。

| Topic | ROS 2 类型 | 频率 / QoS | 语义 |
| --- | --- | --- | --- |
| `/mid360/points` | `sensor_msgs/msg/PointCloud2` | 默认 10 Hz；SensorData / Best Effort / Volatile | 每批约 0.1 秒的点云，默认剔除零距离点 |
| `/mid360/imu` | `sensor_msgs/msg/Imu` | 本台实测约 200 Hz；SensorData / Best Effort / Volatile | 陀螺 rad/s、比力 m/s²，包含重力响应 |
| `/mid360/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz；Reliable，depth 10 | 数据新鲜度、CRC 兼容计数、队列/内核丢包、时钟信息和错误 |

Topic 名在代码中是相对名称，支持 ROS namespace 和 remap。订阅点云/IMU 时使用兼容的 Best Effort QoS。例如：

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
ros2 topic echo /mid360/imu --once --qos-reliability best_effort
ros2 topic echo /mid360/diagnostics --once
```

RViz 配置位于 `config/mid360.rviz`，Fixed Frame 为 `mid360_link`。PC 通过 SSH 看点云用前述 Qt 界面即可。

### 点云二进制接口

`height=1`，小端，`point_step=40`，`row_step=40*width`：

| 字段 | 偏移 | 类型 | 单位 / 定义 |
| --- | ---: | --- | --- |
| `x`, `y`, `z` | 0, 4, 8 | FLOAT32 | m，雷达原生坐标 |
| `intensity` | 12 | FLOAT32 | 原始反射强度 0–255 |
| `tag` | 16 | UINT8 | 原始质量标记，未擅自丢弃低置信点 |
| `offset_time` | 20 | UINT32 | ns，相对本批第一个采样点 |
| `time` | 24 | FLOAT32 | 同一偏移，单位 s |
| `timestamp` | 32 | FLOAT64 | 原始设备时间，单位 s；时间类型见诊断 |

保留字节置零。零距离点过滤后，第一个保留点的 `offset_time` 可能大于零；header 仍表示原始批首时刻。每包末点时间严格按协议的 `time_interval / (N−1)` 插值。UDP 原始日志保留完整 uint64 ns 时间，FLOAT64 秒字段存在浮点精度限制。

默认 `timestamp_mode=host_aligned`：用首次 S600 接收墙钟与设备时间之差建立共享偏移，点云和 IMU 使用同一个偏移，后续间隔跟随设备时钟。**这不是 PTP/GPS 同步，偏移包含首次接收延迟。** `sensor` 模式只接受 time_type 为 PTP/GPS 且与 S600 墙钟差不超过 60 秒的时间戳；需先建立实际同步源。数据流小范围倒序会被丢弃，大幅时间倒退或同步类型变化会重建时间映射并清空未发布点云。

点云默认 frame 为 `mid360_link`，IMU 为 `mid360_imu`。IMU 没有姿态估计，`orientation_covariance[0]=-1`；角速度和加速度协方差为未知。当前不发布安装 TF，不假定两个传感器原点重合，也不宣称已标定到 `base_link`。总装时应补充实际安装外参、统一时间同步，以及具体 SLAM 算法所需的数据适配。这里没有进行运动补偿、建图或导航。

## 本台固件的零 CRC 差异

官方协议定义点云 CRC32 覆盖时间戳与数据。但本台固件 `13.18.2.40` 的点云包 CRC 字段实测固定为 `0`，IMU 和命令 CRC 正常。原始证据在 `diagnostics/mid360/crc_probe.json`；首次严格接收被拒绝的记录保留在 `first_connection.json`。

核心 `Config` / `parse_data` 默认严格拒绝校验不符。仅在显式 `allow_zero_point_crc=true` 时接受零 CRC 点云，每包计入 `point_packets_without_crc`，ROS 诊断保持 WARN，GUI 明示“点云无 CRC”。非零 CRC 不符、IMU CRC 不符、长度/类型/端口错误仍拒绝。**兼容接收不等于这些点云通过了应用层 CRC。**

采集启动会查询并保存数据格式、接收端点、IMU 开关、工作模式；设置并读回接收配置后启动采样。正常关闭时恢复初始配置。强杀或断电无法保证执行恢复；诊断会记录正常关闭时的恢复失败。

## 开发与验收

```bash
# PC 协议 / ROS 消息构造测试（本机需有 sensor_msgs Python 包）
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m pytest -q tests/test_mid360.py

# PC 独占采集实验。在 S600 停止雷达服务后运行，结束后恢复该服务。--record 保存原始流，约 3 MB/s
python3 -m mid360_lidar.capture --duration 30 --allow-zero-point-crc --record

# PC 更新统一工程源码，包括雷达模块，并核对文件哈希
python3 -m tools.deploy_s600_sensors
```

验收证据在项目的 `diagnostics/mid360/`：网络发现、真实原始帧、12 秒原始流、GUI 截图与断开/重连结果，以及 S600 ROS 验收报告。原始 12 秒采集收到 2401728 点和 2402 个 IMU 样本，格式/有效 CRC 错误、内核丢包、SSH 队列丢包计数均为 0；点云零 CRC 包另外计数，不能解释为校验通过。

PC 和 S600 两端各通过 26 项回归测试。S600 独立 ROS 验收 22 秒，订阅到 214 批点云、4294 个 IMU 消息，源时间频率分别为 9.968 Hz / 200.007 Hz；PointCloud2 字段、单位、每点偏移和消息长度均通过检查，端口独占与正常退出通过。保留了首次失败报告：S600 NumPy 对结构化数组 `concatenate` 会压缩填充字节，已改为按声明的 40 字节布局显式分配，确保 `row_step == len(data)`。每批有效点约 1.2 万；原始总采样量约 2 万/批，其余为零距离回波，默认不发布。

底层接收与 SSH 写入使用不同线程、有界队列，慢 PC 不会阻塞 UDP 接收；溢出会明确计数。ROS 使用有界接收队列，过期包不作为新消息发布。计数器的 `counter_discontinuities` 是 UDP 序号不连续次数，可能包含重排，不冒充精确丢包数量。

协议与消息依据：[Livox MID360 官方协议](https://github.com/Livox-SDK/livox_wiki_en/blob/master/source/tutorials/new_product/mid360/livox_eth_protocol_mid360.md)、[Livox SDK2 命令封装](https://github.com/Livox-SDK/Livox-SDK2/blob/master/sdk_core/comm/sdk_protocol.cpp)、[ROS Imu 定义](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg)、[ROS PointCloud2 定义](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)、[ROS 2 QoS](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Quality-of-Service-Settings.rst)。
