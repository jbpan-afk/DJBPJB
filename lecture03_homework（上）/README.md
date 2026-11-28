# PJB的第三讲（上）作业：相机取流与发布节点（本次README已按反馈简洁化）                                                               ——同时第三讲下作业openCV识别装甲板已完成并已实测记录

一个 ROS 2 C++ 节点：从工业相机连续取帧，把**未标注的原图**发布成 `sensor_msgs/msg/Image`。
海康（MVS SDK）与迈德威视（MVSDK）共用同一套接口，换相机不改节点代码

## 目录

```
lecture03_homework/
├── .gitignore                     构建产物不入库
├── README.md
├── results/                       留样帧 + 验证日志
├── tools/check_image_topic.py     实机验收用：校验 data/step/stamp 与画面刷新
└── ros2_ws/src/itl_camera/
    ├── include/itl_camera/
    │   ├── camera_source.hpp      ★ 抽象层：Frame / CameraSource / 工厂
    │   ├── hik_camera.hpp         海康后端（pimpl，头文件不含 SDK 类型）
    │   ├── mindvision_camera.hpp  迈德威视后端
    │   └── mock_camera.hpp        无相机时的替身源
    ├── src/
    │   ├── camera_source.cpp      工厂：auto/hik/mindvision/mock 的选择与报错
    │   ├── hik_camera.cpp         MVS：枚举→打开→关触发→曝光→取帧→归还缓冲
    │   ├── mindvision_camera.cpp  MVSDK：枚举→打开→ISP 转换→取帧
    │   ├── mock_camera.cpp        合成图 / 图片回放
    │   └── camera_node.cpp        取帧线程 + 组帧 + 发布 + 留样
    ├── launch/camera.launch.py
    └── config/camera.yaml
```

**核心**：`CameraSource` 抽象层，节点只认 `open/grab/close`，厂商差异全在 `.cpp` 里，
`camera_node.cpp` 搜不到任何 SDK 名字。
**重点**：SDK 缓冲区是借来的 ，step = width × 每像素字节数`，抓帧超时 ≠ 失败 ， 退出路径必须关相机 

## 依赖与构建

| 项 | 值 |
| --- | --- |
| 相机型号 | 实机：海康 MV-CS016-10UC（serial=DA8541134，USB3.0，IMX273，Bayer RG8，1440×1080）；代码不绑定型号，兼容迈德威视 USB 系列，多机用 `serial` 选 |
| 采集接口 | 海康 GigE Vision / USB3 Vision（由 MVS SDK 封装）；迈德威视 USB（由 MVSDK 封装） |
| 系统 / ROS | Ubuntu 22.04 + ROS 2 Humble |
| 编译 | g++ 11（C++17）、CMake、colcon |
| 库 | rclcpp、sensor_msgs、OpenCV 4.5.4（仅用于 mock 造图和写 PNG） |
| 海康 | MVS for Linux，头文件 `MvCameraControl.h`、库 `libMvCameraControl.so`（默认找 `/opt/MVS`） |
| 迈德威视 | MVSDK（Linux），`CameraApi.h` + `libMVSDK.so`（默认找 `/opt/MindVision`、`/usr/local`） |

SDK 由 CMake 自动探测
## 启动

```bash
# 自动找相机（海康 → 迈德威视），找不到就报错退出，不会偷偷用假数据
ros2 run itl_camera camera_node --ros-args -p source:=auto -p exposure_us:=8000 -p fps:=30.0

# 指定厂商 / 多机时指定序列号
ros2 run itl_camera camera_node --ros-args -p source:=hik -p serial:="DA1234567"

# launch 与参数文件
ros2 launch itl_camera camera.launch.py source:=auto exposure_us:=8000
ros2 run itl_camera camera_node --ros-args --params-file $(ros2 pkg prefix itl_camera)/share/itl_camera/config/camera.yaml
```

常用参数：`source`、`topic`、`frame_id`、`encoding`（bgr8/mono8）、`fps`、`exposure_us`、
`gain_db`、`serial`、`timeout_ms`、`qos_reliability`、`save_frame`、`replay_dir`（仅 mock）。
负值/空值表示「不修改相机当前设置」。

## 话题与 QoS

| 项 | 值 |
| --- | --- |
| 话题 | `/itl/camera/image_raw` |
| 类型 | `sensor_msgs/msg/Image` |
| QoS | `SensorDataQoS`：**BEST_EFFORT** + keep_last 5（`-p qos_reliability:=reliable` 可切换） |
| encoding | `bgr8`（默认，BGR 顺序）/ `mono8` |
| 节点名 | `/camera_node` |

选 best effort 的理由：图像是高频可丢数据，订阅者慢一拍时丢掉旧帧，比积压一队过期画面好。
需要一帧不丢（录包）时用 reliable。

## 时间戳来源

| 源 | header.stamp | 说明 |
| --- | --- | --- |
| 海康 | 优先 `stFrameInfo.nHostTimeStamp`（毫秒 epoch）× 1e6；量级不像 epoch 时退回系统钟 | 帧到达主机的时刻 |
| 迈德威视 | 一律用本进程系统钟 | `uiTimeStamp` 是相机上电后的相对毫秒数，不是 epoch |

`stamp_source` 字段（日志与留样元数据里）会写明 `camera(sdk)` 还是 `host(system clock)`，
不把两种来源混着说不清。帧率统计用「窗口内成功发布帧数 ÷ 观测时长」，不用曝光时间倒数。

## 同帧留样

`results/03_camera_frame.png` 与同名 `.txt` 由**同一条消息**写出（像素直接取自 `msg->data`，
不存在「又抓一帧存下来」导致图文不符）：

| 项 | 值（hik 海康） | 值（mindvision 迈德威视） |
| --- | --- | --- |
| --- | --- |
| 话题 | `/itl/camera/image_raw` | `/itl/camera/image_raw` |
| 分辨率 | 1440 × 1080 | 1280 × 1024 |
| 发布编码 | `bgr8`（step 4320 = 1440×3） | `bgr8`（step 3840 = 1280×3） |
| 保存格式 | PNG（无损，保留原始通道顺序） | PNG（无损，保留原始通道顺序） |
| header.stamp | sec=1795659619 nanosec=866000000（camera(sdk) 相机时间戳） | sec=1795679658 nanosec=213228466（system 系统钟） |
| header.frame_id | `camera_optical_frame` | `camera_optical_frame` |


## 验证记录（`results/03_verify.log`）

- 30 fps 稳定输出（节点每 2 s 自报：`已发布 180 帧，实测 30.0 fps，超时 0 次，错误 0 次`）；
- 订阅端自洽：`data_bytes == step × height`、时间戳严格递增、首末帧不同（证明在发新帧）；
- `Ctrl+C` → `相机已释放`，退出码 0；紧接着重启能正常取流（多次重复验证）。

实机验收时用同一条命令自查，不必盯着 rviz 猜

排错顺序：全黑帧先查镜头/光圈/曝光，取帧超时先查触发模式与链路。

## 总结

- 海康后端已在 MV-CS016-10UC（MVS V5.1.1）实机编译并跑通：30.0 fps、超时 0、错误 0，Ctrl+C 正常释放相机、重启恢复取流。
- 迈德威视后端已按 **MVSDK V2.1.0.49**（`linuxSDK_V2.1.0.49`）的头文件适配完成：`tSdkCameraDevInfo` 里没有 `acModelName`，改用 `acProductName`；改后 `itl_camera` 编译通过，`ldd` 确认 `libMVSDK.so` 正常解析、RUNPATH 已写入 SDK 绝对路径，运行时也能认到 `mindvision` 后端（日志：`本二进制可用后端：hik, mindvision, mock`）
