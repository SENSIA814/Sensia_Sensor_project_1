# 换装前的工作台图册 · 2026-12-01

当时头部和底盘均装有 RealSense D457。当前机器人已在底盘安装 OAK-D Pro AF，原底盘相机移到了头部。[查看当前七设备总览和 OAK 实机界面](../README.md#实机界面图册)

[全部传感器与诊断](#全部传感器与诊断) · [原头部 D457](#头部-d457) · [胸部 D430](#胸部-d430) · [原底盘 D457](#底盘-d457) · [左腕 RGB](#左腕-rgb) · [右腕 RGB](#右腕-rgb)

**以下图册全部为更换相机之前的历史截图。** 2026 年 12 月 1 日在 S600 实机上逐页采集了 31 个可操作页面，以及 5 个视角和下拉选项的截图。公开图降低了 RGB、红外画面和现场几何的细节，设备标识及诊断文本已脱敏或节选。展开设备分组可按页签顺序浏览，点击截图可打开原尺寸大图。相机侧栏的「断开远程预览」只关闭当前预览连接，「停止此相机」会停止这台设备的板端采集。

### 全部传感器与诊断

**全部传感器（历史截图）**　从七张设备卡片检查在线状态、画面和更新频率。点击卡片下方的按钮进入该设备。

[![全部传感器](../assets/ui/overview.webp)](../assets/ui/overview.webp)

<details>
<summary>历史截图 · 展开 N300 PRO、MID360 和诊断页</summary>

**N300 PRO · IMU**　对照姿态视图和四组曲线，读出角速度、含重力加速度及去重力加速度。静置初始化会重置板端相对航向。「显示话题频率」控制供预览使用的数据发布频率。

[![N300 PRO · IMU](../assets/ui/n300.webp)](../assets/ui/n300.webp)

**MID360 · 三维视角**　拖动查看点云与遮挡，滚轮缩放。可按高度、反射强度或距离着色，画面下方显示雷达内置 IMU 读数。

[![MID360 · 三维视角](../assets/ui/mid360.webp)](../assets/ui/mid360.webp)

**MID360 · 俯视**　同一雷达页切换到俯视，可以观察扫描覆盖范围。暂停画面后仍可调整视角。需要留样时，用「保存点云 / IMU 快照」导出当前预览点和状态。

[![MID360 · 俯视](../assets/ui/mid360-top.webp)](../assets/ui/mid360-top.webp)

**IMU / 雷达诊断**　联看 ROS 话题速率、时间、队列与校验状态。设备页的「查看服务」和「读取日志」会在这里留下回执。

[![IMU / 雷达诊断](../assets/ui/diagnostics.webp)](../assets/ui/diagnostics.webp)

</details>

### 头部 D457

<details>
<summary>历史截图 · 展开头部 D457 的 7 个页签及信息下拉视图</summary>

**头部 D457 · 画面总览**　并排查看 RGB、深度、左红外和右红外。鼠标悬停在深度图上可读取该像素的距离。

[![头部 D457 · 画面总览](../assets/ui/head_d457-images.webp)](../assets/ui/head_d457-images.webp)

**头部 D457 · 3D 点云**　左键旋转、右键平移、滚轮缩放，双击恢复视角。侧栏可将当前预览点云保存为 PLY。

[![头部 D457 · 3D 点云](../assets/ui/head_d457-cloud.webp)](../assets/ui/head_d457-cloud.webp)

**头部 D457 · 对齐深度**　观察映射到彩色相机视角的深度图。用侧栏色阶上限调整显示，再悬停读取距离。

[![头部 D457 · 对齐深度](../assets/ui/head_d457-aligned.webp)](../assets/ui/head_d457-aligned.webp)

**头部 D457 · IMU 传感器**　分别查看相机陀螺仪和加速度计的三轴曲线，单位为 rad/s 和 m/s²。

[![头部 D457 · IMU 传感器](../assets/ui/head_d457-imu.webp)](../assets/ui/head_d457-imu.webp)

**头部 D457 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![头部 D457 · 设备与全部信息 · 实时状态](../assets/ui/head_d457-info.webp)](../assets/ui/head_d457-info.webp)

**头部 D457 · 设备与全部信息 · SDK 能力**　在同一页切换到 SDK 能力，查看启动前读取的传感器选项与支持档位。

[![头部 D457 · 设备与全部信息 · SDK 能力](../assets/ui/head_d457-info-sdk.webp)](../assets/ui/head_d457-info-sdk.webp)

**头部 D457 · 设备与全部信息 · ROS 2 Topics**　从下拉框查看话题类型、接收频率和预览状态，用于检查当前页面正在接收哪些数据。

[![头部 D457 · 设备与全部信息 · ROS 2 Topics](../assets/ui/head_d457-info-topics.webp)](../assets/ui/head_d457-info-topics.webp)

**头部 D457 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![头部 D457 · 参数调试](../assets/ui/head_d457-parameters.webp)](../assets/ui/head_d457-parameters.webp)

**头部 D457 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![头部 D457 · 运行日志](../assets/ui/head_d457-logs.webp)](../assets/ui/head_d457-logs.webp)

</details>

### 胸部 D430

<details>
<summary>历史截图 · 展开胸部 D430 的 5 个页签</summary>

**胸部 D430 · 画面总览**　对照深度与左右红外，在深度图上悬停可读出对应像素的距离。胸部模组提供深度和红外通道。

[![胸部 D430 · 画面总览](../assets/ui/chest_d430-images.webp)](../assets/ui/chest_d430-images.webp)

**胸部 D430 · 3D 点云**　旋转或平移纯深度点云以查看视野和空洞，使用侧栏的快照按钮可导出预览 PLY。

[![胸部 D430 · 3D 点云](../assets/ui/chest_d430-cloud.webp)](../assets/ui/chest_d430-cloud.webp)

**胸部 D430 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![胸部 D430 · 设备与全部信息 · 实时状态](../assets/ui/chest_d430-info.webp)](../assets/ui/chest_d430-info.webp)

**胸部 D430 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![胸部 D430 · 参数调试](../assets/ui/chest_d430-parameters.webp)](../assets/ui/chest_d430-parameters.webp)

**胸部 D430 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![胸部 D430 · 运行日志](../assets/ui/chest_d430-logs.webp)](../assets/ui/chest_d430-logs.webp)

</details>

### 底盘 D457

<details>
<summary>历史截图 · 展开底盘 D457 的 7 个页签</summary>

**底盘 D457 · 画面总览**　并排查看 RGB、深度、左红外和右红外。鼠标悬停在深度图上可读取该像素的距离。

[![底盘 D457 · 画面总览](../assets/ui/chassis_d457-images.webp)](../assets/ui/chassis_d457-images.webp)

**底盘 D457 · 3D 点云**　左键旋转、右键平移、滚轮缩放，双击恢复视角。侧栏可将当前预览点云保存为 PLY。

[![底盘 D457 · 3D 点云](../assets/ui/chassis_d457-cloud.webp)](../assets/ui/chassis_d457-cloud.webp)

**底盘 D457 · 对齐深度**　观察映射到彩色相机视角的深度图。用侧栏色阶上限调整显示，再悬停读取距离。

[![底盘 D457 · 对齐深度](../assets/ui/chassis_d457-aligned.webp)](../assets/ui/chassis_d457-aligned.webp)

**底盘 D457 · IMU 传感器**　分别查看相机陀螺仪和加速度计的三轴曲线，单位为 rad/s 和 m/s²。

[![底盘 D457 · IMU 传感器](../assets/ui/chassis_d457-imu.webp)](../assets/ui/chassis_d457-imu.webp)

**底盘 D457 · 设备与全部信息 · 实时状态**　查看标定、TF、元数据，以及设备提供的温度信息。

[![底盘 D457 · 设备与全部信息 · 实时状态](../assets/ui/chassis_d457-info.webp)](../assets/ui/chassis_d457-info.webp)

**底盘 D457 · 参数调试**　按名称筛选参数，在值列编辑可写项，选中该行并应用。刷新可重新读取当前值。

[![底盘 D457 · 参数调试](../assets/ui/chassis_d457-parameters.webp)](../assets/ui/chassis_d457-parameters.webp)

**底盘 D457 · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![底盘 D457 · 运行日志](../assets/ui/chassis_d457-logs.webp)](../assets/ui/chassis_d457-logs.webp)

</details>

### 左腕 RGB

<details>
<summary>历史截图 · 展开左腕 RGB 的 4 个页签及信息下拉视图</summary>

**左腕 RGB · 画面总览**　检查腕部彩色画面、帧率与连接状态。侧栏可保存 RGB 快照或单独复位这台 USB 相机。

[![左腕 RGB · 画面总览](../assets/ui/left_wrist_rgb-images.webp)](../assets/ui/left_wrist_rgb-images.webp)

**左腕 RGB · 设备与全部信息 · 实时状态**　查看帧率、USB 状态、V4L2 控制值及 CameraInfo。

[![左腕 RGB · 设备与全部信息 · 实时状态](../assets/ui/left_wrist_rgb-info.webp)](../assets/ui/left_wrist_rgb-info.webp)

**左腕 RGB · 设备与全部信息 · UVC 能力**　从下拉框查看 UVC 支持的采集档位，可对照驱动报告的实际档位。

[![左腕 RGB · 设备与全部信息 · UVC 能力](../assets/ui/left_wrist_rgb-info-sdk.webp)](../assets/ui/left_wrist_rgb-info-sdk.webp)

**左腕 RGB · 设备与全部信息 · ROS 2 Topics**　从下拉框查看话题类型、接收频率和预览状态，用于检查当前页面正在接收哪些数据。

[![左腕 RGB · 设备与全部信息 · ROS 2 Topics](../assets/ui/left_wrist_rgb-info-topics.webp)](../assets/ui/left_wrist_rgb-info-topics.webp)

**左腕 RGB · 参数调试**　按名称搜索曝光、白平衡等控制项，查看说明与范围。「保存为启动参数」决定下次启动是否沿用。

[![左腕 RGB · 参数调试](../assets/ui/left_wrist_rgb-parameters.webp)](../assets/ui/left_wrist_rgb-parameters.webp)

**左腕 RGB · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![左腕 RGB · 运行日志](../assets/ui/left_wrist_rgb-logs.webp)](../assets/ui/left_wrist_rgb-logs.webp)

</details>

### 右腕 RGB

<details>
<summary>历史截图 · 展开右腕 RGB 的 4 个页签</summary>

**右腕 RGB · 画面总览**　检查腕部彩色画面、帧率与连接状态。侧栏可保存 RGB 快照或单独复位这台 USB 相机。

[![右腕 RGB · 画面总览](../assets/ui/right_wrist_rgb-images.webp)](../assets/ui/right_wrist_rgb-images.webp)

**右腕 RGB · 设备与全部信息 · 实时状态**　查看帧率、USB 状态、V4L2 控制值及 CameraInfo。

[![右腕 RGB · 设备与全部信息 · 实时状态](../assets/ui/right_wrist_rgb-info.webp)](../assets/ui/right_wrist_rgb-info.webp)

**右腕 RGB · 参数调试**　按名称搜索曝光、白平衡等控制项，查看说明与范围。「保存为启动参数」决定下次启动是否沿用。

[![右腕 RGB · 参数调试](../assets/ui/right_wrist_rgb-parameters.webp)](../assets/ui/right_wrist_rgb-parameters.webp)

**右腕 RGB · 运行日志**　查看当前相机的连接事件、参数操作回执和驱动消息。

[![右腕 RGB · 运行日志](../assets/ui/right_wrist_rgb-logs.webp)](../assets/ui/right_wrist_rgb-logs.webp)

</details>
