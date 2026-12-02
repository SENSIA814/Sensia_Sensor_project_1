# S600 统一传感器工作台与 Python / ROS 2 接口

**2026-12-02 接线更新**　底盘已换为 OAK-D Pro AF，板端使用 `python3 -m oak_camera.client --camera chassis_oak_d_pro`，ROS 2 话题前缀为 `/camera/chassis_oak_d_pro/`。原底盘 RealSense 已移至 `head_d457`。11 月 30 日和 12 月 1 日的压测数据对应更换前的硬件。当前配置、话题和维护命令见 [OAK 板端接口](../oak_camera/README.md)。

板载算法接入可先查阅[板端调用手册与七设备功能清单](../docs/S600_BOARD_API.md)。

文中的 `diagnostics/` 路径是运行工具时使用的本机输出目录。实机历史记录和现场影像保存在采集端，仓库提供源码、测试和复现实验的命令。

将 **五相机、N300 PRO、MID360** 接入同一个原生 Qt 上位机。S600 上每个设备独立采集、独立启停；板端 Python / ROS 算法和 PC 预览同时订阅。关闭 PC 窗口只退出预览，不停止 S600 采集。

这里的“固件包”是可部署的 Python 驱动、ROS 2 节点、配置与 systemd 服务，**没有刷写传感器硬件固件**。采集端使用 ROS 2 Jazzy、RealSense SDK、DepthAI 2.30.x 和腕部相机的 V4L2 接口。

## PC 启动

```bash
# 在 PC 克隆的仓库根目录执行
./启动S600传感器工作台.sh
```

原来的 `启动RealSense多相机工作台.sh`、D457 入口也进入此统一窗口。默认 SSH 目标为 `sunrise@192.168.1.135`，可传 `--host` / `--user`。PC 依赖 Python 3、NumPy、PyQt5、OpenCV、PyYAML，不需要安装 ROS 来看远程数据。

首次连接或认证过期时，在 PC 终端登录，密码仅在 OpenSSH 终端中输入：

```bash
ssh -M -S /tmp/d457_s600_control -o ControlPersist=8h \
  -o StrictHostKeyChecking=yes -fN sunrise@192.168.1.135
```

总览显示七设备。五相机原有图像、深度、红外、点云、相机 IMU、参数及快照功能保留。新增：

- N300：原始角速度/加速度、ESKF 姿态与模型、去重力加速度、磁场、温度、气压及厂内姿态参考。
- MID360：三维点云、俯视、旋转平移缩放、按高度/反射强度/距离着色、显示范围、暂停、PLY / NPY 快照，以及内置 IMU 数值。
- 两设备独立启动、停止、重启、服务状态、日志与诊断。界面的停止/重启影响该设备的所有订阅者；关闭界面不影响任何采集服务。
- N300 显示话题频率、MID360 点云发布频率和零距离过滤可保存并重启当前设备。编辑范围受白名单限制；设备地址、身份、串口和 CRC 兼容设置通过板端配置明确修改。
- N300「重新静置初始化」通过 ROS 服务重置板端 ESKF；原始采样继续，所有姿态订阅者都会看到重新初始化。

PC 预览有界缓存、丢弃积压，并标记离线/过期；不是全速无损记录。快照目录为 `diagnostics/s600_sensors/snapshots/`，包含数据新鲜度。显示频率不等于硬件采集频率。

## 预览加速与按需订阅

统一窗口默认只订阅每个相机总览卡片需要的 RGB，D430 订阅深度。打开相机的画面、点云、对齐深度、IMU 或设备信息页时，桥接自动订阅对应内容；切走后释放这些额外订阅。指标显示「未订阅」表示当前页面不接收该流，不表示板端停止采集。相机快照只保存两秒内收到的预览，并在 `freshness.json` 中记录过期而跳过的数据；它不是同步曝光快照。

S600 根据设备、数据类型和协商的预览格式选择传输路径。RGB 支持 VPU 视频编码，JPEG 和无损深度走以下路径。

- **JPU**：彩色和红外的 JPEG 编码，独立本地辅助进程复用硬件编码会话。
- **腕部 MJPEG 透传**：直接发送相机原始 JPEG，保留原始压缩字节，预览不做解码、RGB/YUV 转换或二次编码。新增 `color/image_raw/compressed`，现有 `color/image_raw` 在有订阅者时仍按原分辨率、原帧率解码发布 RGB；这个 RGB 解码分支仍使用 CPU，不宣称已做 JPU 解码。
- **GPU / OpenCL**：保留像素数达到 1280×720 时的 RGB → YUV 转换能力，供需要重新编码的彩色源使用。原先腕部预览的 OpenCL 内核已实测；透传启用后不需要这一转换。小图和灰度继续 CPU 转换。
- **CPU / C++**：全速图像/点云 ROS 接收和最新帧缓存、点云字段读取及抽样在原生线程执行，Python 仅按预览频率取样；16 位深度继续无损 PNG。C++ 接收层不是 GPU 或 BPU 运算，也不是 DDS 零拷贝。

OpenCL 故障会退回 CPU 转换；JPU 不可用、编码错误或超时会结束辅助进程，并退回软件 JPEG。失败尺寸在本次连接中不反复启动硬件进程，重新连接可重试。JPEG 仍是有损预览，内部 Python / ROS Topic 的原图、深度、雷达点云和 IMU 数据接口不变。

新板/重新部署时，用已安装的 S600 multimedia SDK 编译辅助程序：

```bash
# PC：更新源码并编译板端 JPU 辅助程序，不重启采集服务
python3 -m tools.deploy_s600_sensors --build-preview --build-eskf --build-receiver --tune-dds --protect-acquisition --camera-watchdog --prevent-sleep

# 或在 S600 源码目录单独编译
bash d457_camera/native/build.sh
bash d457_camera/native/build_receiver.sh
```

归档包含辅助程序源码，不携带本机生成的 ARM64 二进制。未编译时仍可用软件预览。桥接的 `--jpeg-backend auto|software|jpu`、`--color-conversion auto|cpu|opencl` 可用于诊断；默认均为 `auto`。相机「设备与全部信息 → ROS 2 Topics 与接收状态」中的 `preview.encoder` 显示实际编码计数、转换计数、GPU 名称和回退错误；仅看到设备支持 OpenCL 不能证明实际使用了 GPU。

原生接收器依赖 ROS 2 的 rclcpp / sensor_msgs、CMake 和 nlohmann-json 开发头文件。`S600_PREVIEW_RECEIVER=auto` 默认优先使用 C++，库不可用则回退 Python，`preview.receiver_error` 保留原因；`native` 要求原生库存在，`python` 可做对照或回退。`preview.receiver` / `preview.source_topics` 标明实际接收后端和压缩来源；原始 Topic 名称仍是界面及 Python API 的逻辑名称。切换仅需重新连接 PC 预览，不重启硬件采集。腕部透传和 N300 内部通路变更需要各自服务计划重启，重启时段不计入连续采集验收。

编码验证：S600 上运行 `python3 -m tools.benchmark_preview_encoder`，包含色彩/灰度、变化帧、五路并发和编码进程异常回退。界面验证：PC 上运行 `python3 -m tools.verify_preview_acceleration`。实测结果在 `diagnostics/s600_sensors/acceleration/`；CPU 统计包含整个 S600，不能把所有节省都归因于 JPU/GPU，按需订阅是本次主要优化之一。

多路原图同时被算法和预览订阅时，曾实测 D430 接收降到约 8 Hz，而驱动仍以 30 Hz 发布。为此增加 `fastdds_local.xml`：只使用回环接口 `127.0.0.1`，每个 DDS 接收 socket 请求 16 MiB 缓冲。`--tune-dds` 备份后将系统 `net.core.rmem_max` 上限至少提高到 16 MiB，不改全局默认缓冲，也不降低已有更高上限；持久配置为 `/etc/sysctl.d/70-s600-sensor-dds.conf`，原值和原文件内容保存在板端 `backups/dds-before-*.json`。调整依据见 [Fast DDS 大数据速率文档](https://fast-dds.docs.eprosima.com/en/2.6.x/fastdds/use_cases/large_data/large_data.html)。

加载 `s600_sensors/env.sh` 时，仅在上限足够、使用 Fast DDS 且没有调用者自定义 DDS profile 的情况下启用此配置。此时 `ROS_LOCALHOST_ONLY=0`，本机限制由 XML 的回环接口白名单负责，避免 ROS 改写自定义传输参数；PC 仍走 SSH。重复加载环境不会丢失配置。其他 RMW 或自定义 profile 保持调用者选择，原始 Topic 的 Best Effort QoS 不变。完成调优后重新连接预览或重新启动自己的订阅程序即可，已运行的采集服务不需要重启。

2026-11-30 本机实测，七设备总览、相机预览 8 FPS，硬件配置和七个采集服务 PID 均未变化：

| 指标 | 原版总览，60 秒 | 优化后总览，60 秒 |
|---|---:|---:|
| 整机 CPU 平均（18 核合计按 100%） | 55.4% | 33.7% |
| 整机 CPU 峰值 | 63.9% | 40.3% |
| Wi-Fi 发出流量 | 75.7 Mbit/s | 25.4 Mbit/s |
| 系统内存使用 | 4.27 GiB | 4.27 GiB |

平均 CPU 相对下降约 39%。这是按页订阅、JPU/GPU、线程限制和 DDS 配置的组合结果，不是单独的 GPU 加速比。打开更多数据或添加全速算法订阅会改变负载。最终另做 20 秒 Python / ROS 并发验收：四路彩色约 60 Hz、D430 深度约 30 Hz、N300 约 500 Hz、MID360 点云约 10 Hz / IMU 约 200 Hz；本次 N300 队列和滤波缺样计数无新增。保留此前 D430 接收降速的失败记录与修复后的结果，短时通过不代表已完成长时间运行或断电重启验收。

## 连续运行与故障恢复（2026-12-01）

板端默认使用 `fastdds_shared.xml`：同机大图和点云通过 64 MiB 共享内存段传递，UDP 只绑定回环接口用于发现及与旧进程通信。所有传感器进程以同一个 `sunrise` 用户运行。共享内存减少分片和多订阅者复制，但不是消除所有 ROS 序列化的零拷贝；依据见 [Fast DDS 2.14 共享内存文档](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/transport/shared_memory/shared_memory.html)。独立 ROS 域的 720p60 双订阅者测试中，两端各收到完整 600 帧，发布进程 CPU 时间从 1.167 秒降至 0.941 秒。该小实验不等于整机降幅。

`S600_DDS_TRANSPORT=udp` 可选择保留的 `fastdds_local.xml` 做对照；调用者自定义的其他 DDS 配置与中间件仍优先。改变传输配置须重新启动相应 ROS 进程；PC 重新连接只重启预览桥接。2026-12-01 已在正式长测前依次重启五台相机以应用配置，原始档位及身份绑定不变，计划重启另存记录，不能计入无中断时段。

PC 只为当前可见的图像视图执行色彩和深度显示转换；隐藏页保留原始接收缓存，切回后再渲染。PC OpenCV 固定单线程，避免五相机同时解码和伪彩转换造成线程竞争。IMU/雷达接收线程通过合并后的 Qt 通知及时更新界面数据，绘图按定时器刷新；隐藏的诊断页不重复排版大段 JSON。

2026-12-01 15:05 的日志显示 QEMU 管理通道发送 `guest-suspend-ram`，随后系统休眠，USB、网卡及 GPU 被重新加载；用户确认没有人工操作，上游请求原因尚未确定。持续采集部署增加 `--prevent-sleep`，在 `/etc/systemd/sleep.conf.d/70-s600-sensors.conf` 禁用 systemd 的挂起、休眠及组合睡眠模式，不改重启或关机能力。无需重启采集，安装后查询 login1 的四项能力，必须均为 `no`；原文件备份到 `backups/sleep-before-*.json`。需要恢复睡眠时，按对应备份的 `before` 恢复该文件，原值为空则只删除这个配置文件。直接由宿主机强制暂停虚拟机、断电等情况仍不受此设置保护。

预览桥接以普通调度优先级 `Nice=5` 运行，N300 / MID360 由 `--protect-acquisition` 设置 `Nice=-5`，并可对现有线程即时应用，不重启采集。它不是实时调度保证。每路相机预览默认带宽目标为 1 MiB/s，遇到写出积压会降低预览帧率，界面显示实际目标；原图分辨率和板端采集频率不因此降低。桥接参数 `--preview-mib-s` 可调整此目标；最小预览频率为 1 FPS，因此它不是任意帧大小下的硬性网卡限速。

五相机全流预览曾达到约 78 Mbit/s，并记录到 IMU/雷达预览包的相对传输积压 0.606 秒；当时板端源数据与质量计数正常。为减少共享 SSH/Wi-Fi 通道积压，相机与雷达待发送队列只保留一项，MID360 预览点云增加一级 zlib 无损压缩，PC 传输层还原原始 float32 数据并校验点数和长度，兼容旧版未压缩预览。内部 ROS 点云不压缩、不抽减，预览抽点上限仍为 18000 点。Wi-Fi 干扰、网络断开仍可能导致预览延迟，验收须保留实际异常。

相机和 IMU/雷达 PC 预览在 EOF、解码失败或 15 秒无包后自动重连，重试等待 1、2、4、8 秒封顶。重新连接会恢复当前显示页；离线控制命令被拒绝，未确认的修改、重启、校准不会自动重发。旧图仍按接收时间标记过期。SSH 认证过期仍需要在终端重新登录。

`s600-camera-watchdog.service` 通过注册表选择 RealSense 设备并监控其源帧诊断计数（当前为头部和胸部）。启动或设备重新出现后宽限 30 秒，某启用流 8 秒不增长时，仅恢复这台已启动且 USB 存在的相机；同一台最密集每 60 秒一次。使用 USB ASIC 序列号匹配已绑定的模块，手动停止的服务不会被它启动。`realsense_config/watchdog_status.json` 和该服务日志记录恢复原因。驱动、USB 或网络故障后的恢复会产生可测间隙，不能算成无中断验收。

实机恢复测试只结束测试创建的 SSH 预览子进程：相机画面约 4.5 秒恢复、IMU/雷达约 2.1 秒恢复，七个采集服务 PID / 重启计数不变。这证明自动恢复行为，不能称为网络故障期间无数据间隙。

可复现压力测试（先在板端启动，再在 PC 启动全流预览；两端同时运行）：

```bash
# S600：只读全速订阅五相机 + N300 + MID360，并采集服务和资源状态
cd ~/s600_sensors
source s600_sensors/env.sh
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -m s600_sensors.stress \
  --seconds 1800 --output /tmp/s600_stress

# PC：真实 Qt 窗口的全部预览流并发；结束后恢复正常按页订阅
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 python3 -m tools.stress_s600_gui \
  --seconds 1800 --output diagnostics/s600_sensors/stress/manual_gui
```

PC 可运行 `python3 -m tools.check_sensor_stress --run endurance_final` 获取正在运行的同名测试进度，输出与 `complete` 字段会区分进行中和已完成。

测试记录每流接收间隔、消息时间戳、驱动质量计数增量和服务 PID。相机/雷达点云停顿阈值 0.5 秒，N300 / MID360 IMU 为 0.1 秒，PC 预览为 2 秒；IMU/雷达界面的新鲜度还须小于 0.6 秒。检查前后诊断与新增丢弃/缺样计数；不能只凭服务仍在运行判定通过。相机时间戳抖动可能产生“估算缺帧”，该数字不等于硬件帧计数。Best Effort 话题与最新值缓存也不承诺逐帧无损记录。

失败短测、部署重启、自动恢复与正式长测结果分别保存在 `diagnostics/s600_sensors/stress/`，最终验收以具体报告的 `complete`、`passed` 和持续时长为准。

## S600 服务与固定绑定

### 进程内预览、PC 点云与 VPU 视频（优化 5–7）

本车头部和胸部 RealSense 可分别启用独立 C++ 组件容器，官方相机驱动和只读预览接收组件启用 ROS2 intra-process。全速帧缓存留在硬件所属进程，Python 仅按预览频率通过有界 Unix socket 取样；`preview.receiver=ros2-intra-process` 和每话题 `intra_process_count` 可验证真实交付路径。采样跨进程仍有复制，外部 ROS2 订阅者仍走 DDS；底盘 OAK 使用独立 DepthAI 服务，经 ROS 发布。N300、MID360 和腕部相机也各有独立服务。依据为 [RealSense ROS 官方组件说明](https://github.com/realsenseai/realsense-ros)。

PC 默认从无损 16 位深度、CameraInfo 与深度/彩色外参生成显示点云。RGB 只选时间戳相差不超过 50 ms 的最近预览帧，缺少匹配颜色时显示统一颜色；旧深度不会因重复状态消息变成“新帧”。深度单位保持毫米，点云为米。板端算法订阅的原始 PointCloud2、分辨率、帧率和相机身份不变。这里迁移到 PC 的是显示计算，不宣称全部传感器计算已经转移到 GPU/BPU。

RGB 预览支持 S600 VPU H.264/H.265，默认 `auto`：RealSense 原始 RGB 使用 H.264，腕部保留相机原生 MJPEG 直通以避免解码再编码。显式选择 `h264` / `h265` 时，腕部也可在预览频率转码。视频采用无 B 帧的短 GOP，附带编码会话、序号和关键帧标记；接收缺帧后等待/请求 IDR，硬件编码错误回退 JPEG，PC 解码失败协商 JPEG。深度仍使用无损 PNG，不送入有损视频编码。VPU 接口见 [S600 官方 codec 文档](https://developer.d-robotics.cc/rdk_s_doc/en/Advanced_development/multimedia_development/multimedia_development/codec)。

```bash
# PC 编译视频解码器：需要 C++、pkg-config、libavcodec-dev、libavutil-dev、libswscale-dev
bash d457_camera/native/build_pc_decoder.sh
# 部署并构建板端组件和 VPU 编码器；本命令不重启采集
python3 -m tools.deploy_s600_sensors --build-receiver --build-video
# PC 正常打开；也可显式选择 H.265 预览
./启动S600传感器工作台.sh
S600_RGB_PREVIEW=h265 ./启动S600传感器工作台.sh
# 仅回退预览格式，不改硬件采集
S600_RGB_PREVIEW=jpeg S600_CLOUD_PREVIEW=board ./启动S600传感器工作台.sh

# S600：逐台启用/回退组件，需要计划内重启所选相机
cd ~/s600_sensors
source s600_sensors/env.sh
python3 -m realsense_multi.composition chest_d430
sudo systemctl restart realsense-camera@chest_d430.service
# 回退示例（配置先备份到 backups/composition-before-*.json）
python3 -m realsense_multi.composition chest_d430 --disable
sudo systemctl restart realsense-camera@chest_d430.service
```

不安装 PC 解码器时自动使用 JPEG。组件未构建时拒绝启用；运行配置要求组件但构建文件缺失时保留独立采集入口。`tools.verify_preview_composition` 验证进程内交付和 socket 边界，`tools.verify_live_composition --output /tmp/live_composition.json` 核对真实相机进程内计数及同时间戳点云几何，`tools.verify_vpu_preview --output /tmp/vpu_probe` 验证两种编码、两种分辨率、丢帧恢复和编码进程异常回退。验收记录位于 `diagnostics/s600_sensors/optimization_567/`。

2026-12-01 本机验收：三台相机实际进程内交付与同帧点云几何通过；H.264/H.265 两种分辨率、关键帧恢复、PC 解码兼容性通过；Python 回归 110 项通过。原始档位保持不变时，全流负载两段 60 秒平均 CPU 为 63.77% / 63.63%，上一版为 67.75% / 67.87%（整机 18 核合计 100%）；纯采集约 17.88%，与上一版 17.66% 接近。全流内存约 6.92–6.93 GiB，上一版约 6.76 GiB。不同时间的整机测量不能作为某一硬件单独的加速比；受预览带宽预算影响，整体 Wi-Fi 输出仍约 46 Mbit/s。

更换底盘前（2026-12-01）板端 600 秒测试通过：30 路原始 ROS 流共 2,052,077 条消息，未检测到接收停顿、时间戳倒退、质量计数增量或服务重启，最大接收间隔 0.135 秒。PC 700 秒预览完成但严格连续性验收未通过：两次 IMU/雷达显示新鲜度告警（一次相对积压 0.643 秒，一次接收年龄 0.624 秒），最大预览接收间隔 1.297 秒；均自行恢复，未重连，VPU 编解码无错误。内核记录 22 条 Wi-Fi `txwd is not idle` 告警，未见 USB 断开；无线告警与显示延迟的因果关系未单独验证。记录完整保留，不能声称全链路零卡顿。测试结束后另修正腕部自动模式在话题发现阶段临时转码的问题；稳定阶段策略、采集参数与上述长测一致，并重新检查实际界面启动和切页。

板端工程入口为 `~/s600_sensors`。进入目录后运行 `source s600_sensors/env.sh` 加载环境。

| 设备 | 固定绑定 | systemd 服务 |
|---|---|---|
| 头部 RealSense（SDK D455） | 原底盘 RealSense，序列号尾号 0386 | `realsense-camera@head_d457` |
| Chest D430 | SN `143322073322` | `realsense-camera@chest_d430` |
| 底盘 OAK-D Pro AF | DepthAI MXID | `oak-camera@chassis_oak_d_pro.service` |
| Left Wrist RGB | 原左腕 USB by-path | `uvc-camera@left_wrist_rgb` |
| Right Wrist RGB | 原右腕 USB by-path | `uvc-camera@right_wrist_rgb` |
| N300 PRO | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B0B030614-if00`，921600 / 8N1 | `n300-imu` |
| MID360 | `192.168.1.132`，S600 `eth1` 接收地址 `192.168.1.50/32` | `mid360-lidar` |

每个服务只拥有自己的硬件。串口和雷达 UDP 端口独占，阻止第二个直接驱动争用；多个 Python / ROS **订阅者**可以并存。

雷达每次服务启动前执行 `network_setup.py`，依据保存配置恢复 eth1 地址和 `/32` 雷达专用路由。保持原有 Wi-Fi、默认路由和 eth1 的其他地址；发现冲突路由时拒绝覆盖。eth1 是本台 S600 的显式网口绑定，换网口须修改该文件。驱动本身以 sunrise 普通用户运行。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl status n300-imu mid360-lidar --no-pager
sudo systemctl restart n300-imu
journalctl -u mid360-lidar -n 40 --no-pager
```

新驱动掉线或采集线程异常时退出，由 systemd 每 5 秒重新启动。缺少设备会持续报错重试，不伪造数据。常规重启已验证；拔线、整机重启和长时间压力测试须按实际验收记录判断，不能由“已启用开机启动”推断全部通过。

N300 ESKF v1.2 可使用可选的 `eigen-fp64` 内核，将六维误差状态和协方差的固定尺寸矩阵运算放在本机 C++ 中执行，仍使用 CPU，方程、噪声参数和 500 Hz 积分频率不变。双精度、不启用 fast-math、不启动额外计算线程。2026-12-01 S600 对照 4000 步：NumPy / Eigen CPU 时间为 1.362 / 0.205 秒，最终状态与协方差最大差异约 7.3e-16；另有 3000 步逐步轨迹回归验证。它不等于整个滤波服务下降 85%，实际服务资源与连续性须看长测报告。

源码部署增加 `--build-eskf`，板端也可运行 `bash n300_imu/native/build.sh`，依赖 g++ 和 Eigen3 开发头文件。ROS `colcon build` 的 setuptools 路径会尝试编译同一内核。`N300_ESKF_BACKEND=auto` 默认在库可用时使用它，缺失时保留 NumPy；`numpy` 强制原实现，`native` 要求内核存在。`/n300/filter_diagnostics` 的 `eskf_backend` / `backend_error` 标明实际后端。更换运行后端需要重新启动 N300 服务并静置重新初始化；归档只有源码，不分发此机器的已编译二进制。

N300 服务内部有两个进程：`n300_driver` 独占串口并发布原始量，`n300_eskf` 订阅完整原始样本并发布姿态。这样滤波计算不会占用串口采集/发布的 Python GIL。两者由同一个 `n300-imu.service` 管理，滤波进程异常会触发服务恢复；PC 不参与姿态计算。

内部默认通过 `/n300/raw_binary` (`std_msgs/UInt8MultiArray`) 传递版本化二进制样本，布局见 `n300_imu/binary.py`；纳秒时间戳为整数、传感器数值为 float64，保留 HI91 原始帧和全部字段。公开 `/n300/raw` JSON 格式不变，有订阅者时仍按 500 Hz 发布。独立使用旧 JSON 输入的滤波节点可设置只读启动参数 `input_transport:=json`。ESKF 仍逐样本积分，只有欧拉角、去重力加速度、调试字段等显示整理按 `preview_hz` 执行；默认 `Estimator.update(sample)` 仍返回完整数据。诊断新增内部通路及 JSON/二进制发布计数。

## ROS 2 Topics

在 S600 中加载 `s600_sensors/env.sh`。默认 `ROS_DOMAIN_ID=99`，本机 DDS 发现。PC 通过 SSH 订阅桥接，不需要把 ROS DDS 暴露到 Wi-Fi。数据使用 SensorData / Best Effort / Volatile；诊断发布为 Reliable。订阅端使用兼容 QoS。

| Topic | 类型 | 默认频率 / 含义 |
|---|---|---|
| `/n300/imu_raw` | `sensor_msgs/msg/Imu` | 500 Hz，原始标定角速度 rad/s、比力 m/s²，含重力；无姿态 |
| `/n300/imu` | `sensor_msgs/msg/Imu` | 500 Hz，同样的原始向量 + 板端 ESKF v1.2 姿态；未初始化时姿态无效 |
| `/n300/mag` | `sensor_msgs/msg/MagneticField` | 500 Hz，特斯拉；协议 µT 已换算 |
| `/n300/temperature` | `sensor_msgs/msg/Temperature` | 5 Hz，摄氏度 |
| `/n300/pressure` | `sensor_msgs/msg/FluidPressure` | 5 Hz，帕 |
| `/n300/raw` | `std_msgs/msg/String` | 500 Hz JSON，完整 HI91 字段、原始帧十六进制、板端接收时间与映射时间 |
| `/n300/sample` | `std_msgs/msg/String` | 默认 50 Hz JSON，ESKF、原始量、去重力加速度及初始化状态，供预览 |
| `/n300/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz，采样/发布计数、队列丢弃、CRC、时钟、当前参数 |
| `/n300/filter_diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz，ESKF 接收/发布计数、输入缺样、过期丢弃、初始化状态 |
| `/mid360/points` | `sensor_msgs/msg/PointCloud2` | 默认约 10 Hz，完整 XYZ、intensity、tag、offset_time、time、timestamp |
| `/mid360/imu` | `sensor_msgs/msg/Imu` | 约 200 Hz，雷达内置 IMU，无姿态 |
| `/mid360/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 1 Hz，接收、丢包、CRC 兼容、时间与参数 |
| `/camera/<alias>/...` | 原有标准图像、点云、IMU 等 | 底盘为 `/camera/chassis_oak_d_pro/`。[五相机话题与服务](../realsense_multi/README.md) |

`/n300/recalibrate`：`std_srvs/srv/Trigger`，静置至少 2 秒重新估计零偏，并把相对航向归零。

```bash
ros2 topic echo /n300/imu_raw --once --qos-reliability best_effort
ros2 topic hz /mid360/points
ros2 service call /n300/recalibrate std_srvs/srv/Trigger '{}'
```

N300 frame 为 `n300_link_rfu`：X 右、Y 前、Z 上。保留原传感器右手 RFU 坐标，**不是已经变换到机器人 base_link 的 FLU 数据**。ESKF 四元数将此传感器坐标旋转到启动时定义的重力对齐参考系，Yaw 为启动相对角，不是磁北。原有 ZXY 欧拉显示约定保留；ROS 消费者应优先使用四元数。`/n300/imu` 的 `linear_acceleration` 仍含重力；去重力数据在 `/n300/sample` 的 `linear_acc_body_m_s2` / `linear_acc_world_m_s2`。

姿态不可用时 `orientation_covariance[0]=-1`，其他未知协方差为零；使用 ROS 官方 [Imu 消息约定](https://raw.githubusercontent.com/ros2/common_interfaces/jazzy/sensor_msgs/msg/Imu.msg)。使用 [rclpy SensorData QoS](https://raw.githubusercontent.com/ros2/rclpy/jazzy/rclpy/rclpy/qos.py) 的兼容订阅。EKF 内部误差协方差没有冒充已标定的绝对姿态误差。

N300 时间以首个接收时刻锚定 S600 墙钟，后续间隔跟随设备毫秒计数，处理回绕、重复和重置。MID360 沿用共享设备时钟映射，详细点云布局见 `mid360_lidar/README.md`。这些是主机时间映射，**不是 PTP/硬件同步**。没有发布虚构的安装外参，也没有把各相机、N300、雷达点云自动融合。

## Python 调用

在 S600 内：

```python
from s600_sensors.client import SensorSuite

with SensorSuite(cameras=("head_d457", "chest_d430", "chassis_oak_d_pro",
                          "left_wrist_rgb", "right_wrist_rgb")) as robot:
    while True:
        robot.spin_once(timeout=0.01)
        if robot.imu.fresh("imu_raw"):
            imu = robot.imu.latest["imu_raw"]       # 原始 ROS Imu，SI 单位
        if robot.imu.fresh("sample"):
            attitude = robot.imu.json("sample")    # 四元数、RPY、零偏、初始化状态
        if robot.lidar.fresh("points"):
            points = robot.lidar.points()          # 完整结构化 NumPy 数组
            xyz = points[["x", "y", "z"]]
            offsets_ns = points["offset_time"]
        head = robot.cameras["head_d457"]
        if head.fresh("color/image_raw"):
            rgb = head.image()                     # RGB uint8，不是 BGR
        if head.fresh("depth/image_rect_raw"):
            depth_mm = head.image("depth/image_rect_raw")
```

`SensorSuite` 默认只订阅所选相机的 RGB、深度和 CameraInfo；每台相机使用独立本机订阅进程，避免图像反序列化争用 IMU 的 Python GIL。`robot.cameras[...]` 为最新数据代理，`image()` / `latest[key]` 按需取回完整原图或 ROS 消息，`sequences` 是对应订阅进程的实际接收计数，`fresh()` 检查真实接收时间。`close()` 会回收这些子进程，不停止硬件采集。

`camera_streams=(...)` 可以显式增加 `infra1/image_rect_raw`、`depth/color/points` 等；`camera_streams=None` 请求相机的所有话题。需要直接 ROS Node 对象时，使用原 `CameraClient`，同样支持 `streams=(...)`。重图像计算、全流记录或逐帧相机算法应在独立进程中直接订阅；每轮重复复制全部原图仍会占用调用者时间。

对象的 `latest` 是最新值缓存，`sequences` 是实际收到的消息数；它不是逐样本无损队列。`fresh()` 检查本机接收新鲜度，重新读取缓存不会生成新帧。需要逐个样本处理时，使用 ROS 回调并把重计算移出回调，或用 rosbag2 记录；用消息 header 时间戳，而不是 PC 绘图时刻做积分。

已有 ROS 程序可以直接导入 `N300Client`、`Mid360Client` 或原 `CameraClient`，自行管理 rclpy / executor。`selected=("imu_raw", "diagnostics")` 等参数限制传感器订阅范围，避免无用反序列化。调用 `destroy_node()` / `SensorSuite.close()` 只关闭订阅对象。

无需 ROS 的直接硬件调用也保留：

```python
# 先显式停止 n300-imu.service，确保只有一个串口拥有者。
from n300_imu.driver import Driver
with Driver() as imu:
    for measurement in imu.poll(timeout=0.1):
        sample = measurement.sample
        print(sample.as_dict())
```

MID360 的无 ROS `mid360_lidar.driver.Driver` 保留不变。直接硬件模式与常驻服务互斥；PC 日常使用统一工作台。旧 `n300_imu.app` / `mid360_lidar.app` 直接采集入口仍供专项实验使用，运行前应停止对应常驻服务，实验后恢复。原 N300 三算法与历史数据分析代码仍保留；统一服务只在板端运行基线 ESKF，不把三算法计算重新塞入采集线程。

## 配置、部署与总装

`sensor_config/n300.yaml` / `sensor_config/mid360.yaml` 是 S600 的持久启动参数。代码更新保留这些文件和所有相机配置；远程参数保存有备份与原子替换。普通 ROS 动态参数修改采集参数会被拒绝，须修改启动配置并重启，防止参数显示与硬件行为不一致。

```bash
# PC：备份原板端源码、上传、逐文件 SHA256 核对，然后安装两个独立服务
python3 -m tools.deploy_s600_sensors --install --build-preview --build-eskf --tune-dds --protect-acquisition --camera-watchdog

# PC：更新源码并构建 JPU 预览；运行中的服务按需单独重启
python3 -m tools.deploy_s600_sensors --build-preview --build-eskf --tune-dds --protect-acquisition --camera-watchdog

# PC：打包源码与默认配置，便于保管/迁移
python3 -m tools.deploy_s600_sensors --archive publish/S600传感器集成包.tar.gz
```

归档包含七个驱动、工作台与公共接口模块，以及部署工具、测试和文件校验清单。它不包含 ARM64 系统依赖、RealSense 厂商二进制 SDK、PC 凭据、录制文件或板端当前相机绑定；迁移到新板前须安装相应依赖并复制已确认的设备配置。现有 S600 不需要重新安装相机驱动。

N300 与 MID360 都有独立 `ament_python` 包，方便加入总装工作区：

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
colcon build --base-paths n300_imu mid360_lidar \
  --packages-select n300_imu mid360_lidar
source install/setup.bash
# 以下两条按设备择一执行。手动启动前先停止对应的 systemd 服务，退出后恢复。
ros2 launch n300_imu n300.launch.py params_file:="$PWD/sensor_config/n300.yaml"
ros2 launch mid360_lidar mid360.launch.py params_file:="$PWD/sensor_config/mid360.yaml"
```

默认推荐由现有 systemd 服务采集，总装算法直接订阅。安装 TF、各传感器时间同步、SLAM/导航和融合定位属于后续总装配置。

## 验证与已知边界

验证程序：`python3 -m s600_sensors.verify`（S600，只读）；`python3 -m s600_sensors.verify_lifecycle` 会依次短暂停止 N300/MID360，验证其他设备继续工作并恢复服务。PC 截图验收为 `python3 -m tools.verify_s600_sensor_gui`。

验收文件保存在 PC `diagnostics/s600_sensors/`。保存实测通过项和失败后修复过程，不把“能打开窗口”当作采样率通过。

MID360 本台固件的点云 CRC 字段为零，使用原先明确启用的兼容选项，诊断维持 WARN 并统计 `point_packets_without_crc`；非零错误 CRC 和错误 IMU CRC 仍被拒绝。N300 的 CRC、采样缺失、队列丢弃计数单独显示，不能由实时指示灯推断无丢包。
