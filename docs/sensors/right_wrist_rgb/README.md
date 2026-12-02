# 右腕 DECXIN RGB

该相机用于观察右手腕前方的彩色画面。两腕可能报告相同的出厂序列号，系统按各自的 USB 物理 capture 端口绑定。算法使用安装位别名可避免左右互换。

**本次启动档位（2026-12-03）**　V4L2 请求 MJPG 1280×720 @ 60 Hz。相机产生的 JPEG 可以按帧直接保存或转发，原始 RGB 图由驱动在有订阅者时解码。此配置只提供单目彩色。 这里给出驱动配置。实际接收率和丢帧情况见[项目展示页](../../SHOWCASE.md)。

## 在 S600 上读取第一条消息

每个新终端先加载板端环境。该设备的 ROS 节点为 `/camera/right_wrist_rgb`，采集服务为 `uvc-camera@right_wrist_rgb.service`。以下命令均与已运行的采集服务并行。

```bash
cd ~/s600_sensors
source s600_sensors/env.sh
systemctl is-active uvc-camera@right_wrist_rgb.service
ros2 topic echo /camera/right_wrist_rgb/color/camera_info --once --field header.frame_id --qos-reliability best_effort
python3 -m realsense_multi.client --camera right_wrist_rgb --seconds 5
```

PC 在工程目录运行 `./启动S600传感器工作台.sh`，在「全部传感器」中选择右腕卡片。远程面板提供图像和状态预览，板端算法通过以下接口获取原始数据。

## ROS 2 发布话题

表中是 2026-12-03 直接按本机节点名枚举到的发布端。QoS 的 `R/V` 表示 Reliable、Volatile，`B/V` 表示 Best Effort、Volatile，`R/T` 表示 Reliable、Transient Local。CLI 查看实时图像可指定 `--qos-reliability best_effort`；想拿到已经发布的一次性标定，需指定 `--qos-reliability reliable --qos-durability transient_local`。发布者存在与当前有新帧要分别检查。

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/camera/right_wrist_rgb/color/camera_info` | `sensor_msgs/msg/CameraInfo` | B/V | `color/camera_info` | 随采集帧给出宽、高和时间戳。本机尚未标定，`k[0] == 0`，外部标定后方可用于反投影。 |
| `/camera/right_wrist_rgb/color/image_raw` | `sensor_msgs/msg/Image` | B/V | `color/image_raw` | RGB8 彩色图，H×W×3，uint8；用 `header.stamp` 对齐其他流。 |
| `/camera/right_wrist_rgb/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | B/V | `color/image_raw/compressed` | 单帧 MJPEG/JPEG。直接读取 `format` 和 `data` 字节，下游订阅触发发布。 |
| `/camera/right_wrist_rgb/status` | `std_msgs/msg/String` | R/V | `status` | JSON 状态字符串。读 `online/active_profile/fps/frame_age/controls/raw_published/jpeg_published/software_decodes/error`。 |

### 共享话题与 ROS 协议话题

| 话题全名 | 消息类型 | 发布 QoS | Python 键或入口 | 内容与用途 |
| --- | --- | --- | --- | --- |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | R/V | `diagnostics` | 本机诊断项与状态等级。按 `status[].hardware_id` 或状态名称筛选。 |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | R/V | 原生 rclpy | 全图参数变更事件。按 `node` 等于本机节点全名筛选。 |
| `/rosout` | `rcl_interfaces/msg/Log` | R/T | 原生 rclpy | 节点日志。可按 `name`、`level` 与 `stamp` 筛选。 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | R/T | `tf_static` | 本机固定坐标变换。按 `transforms[].child_frame_id` 的设备前缀筛选。 |

本机节点直接从 USB 获取数据，控制由参数服务处理。本次节点图中订阅端数量为 0。

图像和相机内参使用 `right_wrist_rgb_color_optical_frame`，图像按 S600 主机收帧时刻加时间戳。`/tf_static` 发布 `right_wrist_rgb_link` 到光学坐标系的变换。设备未标定时仍会发布 CameraInfo，可用于读取尺寸和时间。原始彩色、压缩图与 CameraInfo 的发布 QoS 队列深度为 2。

## 板端 Python

下例初始化一个 ROS 节点，显式选择需要的数据流，等待一帧后退出。可将代码保存为 Python 文件并在已加载环境的 S600 终端运行。

```python
from time import monotonic
import rclpy
from realsense_multi.client import CameraClient

rclpy.init()
key = "color/image_raw/compressed"
camera = CameraClient("right_wrist_rgb", streams=(key,))
try:
    deadline = monotonic() + 8
    while monotonic() < deadline and not camera.fresh(key):
        camera.poll(timeout=0.05)
    if camera.fresh(key):
        jpeg = camera.latest[key]
        print(jpeg.header.frame_id, jpeg.format, len(jpeg.data))
        # 将此帧保存为 JPEG，文件名按手腕位置区分
        from pathlib import Path
        Path("right_wrist_rgb.jpg").write_bytes(bytes(jpeg.data))
    else:
        raise TimeoutError("八秒内未收到所选流，请检查相机服务、连接和启用的档位")
finally:
    camera.destroy_node()
    rclpy.shutdown()
```

### 访问其他数据

导入 `realsense_multi.client.CameraClient`，调用 `CameraClient("right_wrist_rgb", streams=(... ,))`。两台腕部优先用各自的安装位别名。私有话题的 Python 键为上表全名去掉 `/camera/right_wrist_rgb/` 后的部分。以下方法可直接用于自定义算法。

| 调用 | 数据与行为 |
| --- | --- |
| `camera.poll(timeout=0.05)` | 处理一次 ROS 回调并返回最近消息的字典。已有 executor 时可直接加入 `camera` 并由 executor 驱动。 |
| `camera.latest[key]` | 原始 ROS 消息。先用 `key in camera.latest` 或 `fresh` 确认已收到数据。 |
| `camera.sequences.get(key, 0)`、`camera.received.get(key)` | 本客户端的接收计数与最近到达的单调时钟秒值。 |
| `camera.fresh(key, max_age=0.5)` | 检查新鲜度；消息对时应使用消息头时间戳。 |
| `camera.image(key)` | 指定 `color/image_raw` 并订阅后获取 H×W×3、uint8 的 RGB 数组副本。 |
| `camera.latest["color/image_raw/compressed"]` | CompressedImage；`bytes(msg.data)` 是一个完整 JPEG，需像素时可单独订阅 `color/image_raw`。 |
| `camera.latest["color/camera_info"]` | 从 `width/height/header` 读取本相机尺寸、坐标系和主机收帧时间。 |
| `json.loads(camera.latest["status"].data)` | 先 `import json`，在选流中包含 `status`。返回本机驱动状态字典。 |
| `camera.latest["tf_static"]`、`camera.latest["diagnostics"]` | 共享 TF 与诊断由客户端独立订阅，并过滤到本机。系统日志和参数事件通过原生 rclpy 订阅。 |
| `camera.discover()`、`camera.destroy_node()` | 重扫本机命名空间，或释放订阅。客户端还会约每 2 秒发现新增话题。 |

使用 `streams=None` 会发现并订阅可用流，包括可能触发附加计算的流。多设备程序可使用 `from s600_sensors.client import SensorSuite`，通过 `with SensorSuite(cameras=("right_wrist_rgb",), camera_streams=("color/image_raw/compressed",)) as suite:` 获取 `suite.cameras["right_wrist_rgb"]`。相机代理在独立进程订阅，提供 `latest/sequences/fresh/image`。N300 和 MID360 的回调由 `suite.spin_once(timeout=0.02)` 驱动。

## ROS 服务与参数

<details>
<summary>展开此节点全部 ROS 服务名称与类型</summary>

| 服务全名 | 服务类型 | 用途 |
| --- | --- | --- |
| `/camera/right_wrist_rgb/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` | 按名称读取参数描述、类型、只读属性和范围。 |
| `/camera/right_wrist_rgb/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` | 按名称查询各参数类型。 |
| `/camera/right_wrist_rgb/get_parameters` | `rcl_interfaces/srv/GetParameters` | 按名称读取当前值。 |
| `/camera/right_wrist_rgb/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` | 查询 ROS 接口的类型描述。 |
| `/camera/right_wrist_rgb/list_parameters` | `rcl_interfaces/srv/ListParameters` | 按前缀和深度枚举参数名称。 |
| `/camera/right_wrist_rgb/set_parameters` | `rcl_interfaces/srv/SetParameters` | 逐项设置可写参数，查看各项结果。 |
| `/camera/right_wrist_rgb/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | 将一组参数作为单次更新提交。 |

</details>

### 运行参数

`color_profile` 只能选择本机列出的 MJPG 档位，修改后将重新打开本相机。手动曝光先设 `auto_exposure=1`，`exposure_time_absolute` 每单位 100 µs。手动色温（K）要求先关闭 `white_balance_automatic`。硬件控制支持的整数范围、步长与菜单可以用 `ros2 param describe` 查询。

<details>
<summary>展开参数名称与类型索引（本轮节点实际列出 21 项）</summary>

名称来自本轮板端 ROS 参数清单，类型和只读标记对照同驱动的设备参数描述记录。固件、已加载处理块和当前硬件会影响参数集合，实际接入时可用下方 `ros2 param list` 刷新。

| ROS 类型 | 描述符只读 | 参数名 |
| --- | --- | --- |
| bool | 否 | `exposure_dynamic_framerate`、`use_sim_time`、`white_balance_automatic` |
| bool | 是 | `start_type_description_service` |
| integer | 否 | `auto_exposure`、`backlight_compensation`、`brightness`、`contrast`、`exposure_time_absolute` |
| integer | 否 | `gain`、`gamma`、`hue`、`power_line_frequency`、`saturation` |
| integer | 否 | `sharpness`、`white_balance_temperature` |
| string | 否 | `color_profile` |
| string | 是 | `device_path`、`frame_id`、`hardware_id`、`pixel_format` |

</details>


```bash
ros2 node info /camera/right_wrist_rgb
ros2 param list /camera/right_wrist_rgb
ros2 param describe /camera/right_wrist_rgb color_profile
ros2 param get /camera/right_wrist_rgb color_profile
ros2 topic info --verbose /camera/right_wrist_rgb/color/camera_info
journalctl -u uvc-camera@right_wrist_rgb.service -n 30 --no-pager
```

持久配置在 `~/s600_sensors/realsense_config/right_wrist_rgb/camera.yaml`，相机注册表记录该别名对应的硬件绑定。操作服务、改档位前应考虑该设备的在用订阅者。

[七设备索引](../README.md) · [五相机设备管理](../../board/CAMERAS.md) · [板端综合调用](../../S600_BOARD_API.md) · [客户端源码](../../../realsense_multi/client.py)

## 工作台实机画面

右腕独立彩色预览页。图为 12 月 1 日的腕部相机界面记录。

[![右腕独立彩色预览页。图为 12 月 1 日的腕部相机界面记录。](../../../assets/ui/right_wrist_rgb-images.webp)](../../../assets/ui/right_wrist_rgb-images.webp)
