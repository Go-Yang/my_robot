# my_robot

基于 ROS 2 的机器人项目工作空间（colcon workspace）。

完整的包分层、运行时节点、话题/TF、建图后端、启动流程和并发模型见
**[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**；所有可调参数见
**[docs/PARAMETERS.md](docs/PARAMETERS.md)**。

## 环境

本项目当前适配的实测环境：

| 项         | 版本                                                                     |
| ---------- | ------------------------------------------------------------------------ |
| 系统       | Ubuntu 24.04 (noble)                                                     |
| ROS 2      | **Jazzy**（`/opt/ros/jazzy`）                                    |
| Gazebo     | Gazebo Sim 8.11.0（Harmonic），随 `ros-jazzy-ros-gz` 的 vendor 包提供  |
| 仿真机器人 | **TurtleBot 4 Lite**（`ros-jazzy-turtlebot4-*`，唯一仿真机器人） |

> Ubuntu 24.04 上 **不支持** ROS 2 Humble，也装不了 Gazebo Classic（gazebo11 已 EOL）。
> 仿真用的是新一代 Gazebo Sim（`gz sim`），走 `ros_gz` 桥接，不是 Classic。
>
> TB4 仿真是默认机器人，需要先装：
> `sudo apt install ros-jazzy-turtlebot4-simulator`（53 个包，下载约 14 MB）。

## 目录结构

```
my_robot/
├── build.sh              # 清理 + 完整构建 + 检查包
├── run.sh                # 直接运行主节点
├── sim.sh                # 自动 source 环境并启动仿真 + 主节点
├── build_and_run.sh      # 构建 + 运行
├── make.sh               # 分档构建：lib / core <包名> / main
└── src/
    ├── my_robot_msgs/            # 消息包（公共依赖）
    │   └── msg/MyCustomMessage.msg
    │
    ├── robot_control_lib/        # 控制库
    │   ├── include/robot_control/control.h
    │   └── src/control.cpp
    │
    ├── sensor_interface_lib/     # 传感器接收库（scan / odom / imu）
    │   ├── include/sensor_interface/sensor_node.h
    │   └── src/node/
    │       ├── sensor_node.cpp
    │       └── sensor_monitor_main.cpp   # sensor_monitor 自检节点
    │
    ├── mapping_lib/              # 建图 facade：odom_grid / slam_toolbox / custom_slam
    ├── navigation_lib/           # A* 全局规划 + 路径跟踪 + 前沿自动探索
    │
    ├── my_robot_bringup/         # 仿真环境、机器人、launch、rviz、配置
    │   ├── worlds/room_world.world       # 四室 + 走廊测试环境
    │   ├── urdf/                         # TurtleBot4 模型副本（OAK-D 已恢复）
    │   ├── launch/sim_turtlebot4.launch.py  # Gazebo + TB4 + 官方桥接
    │   ├── launch/bringup.launch.py      # 仿真 + 主节点
    │   ├── launch/localization.launch.py # map_server + AMCL 静态地图定位
    │   ├── scripts/world_lidar.py        # CPU 射线投射生成 /scan（TB4）
    │   ├── scripts/map_to_world.py       # 灰度地图 → Gazebo world
    │   ├── config/amcl.yaml              # AMCL 定位参数
    │   ├── config/slam_toolbox.yaml      # slam_toolbox 建图参数
    │   └── rviz/my_robot.rviz
    │
    └── my_robot_project/         # 顶层调度，链接上面各库
        ├── CMakeLists.txt
        ├── package.xml
        └── src/main.cpp
```

每个库都把公开头文件放在 `include/<包名>/` 下并导出 CMake target，`src/` 下**只放实现文件**——
同名头文件不要在两处各放一份，`#include "xxx.h"` 会优先命中 `src/` 那份，容易和下游用到的不一致。

## 构建与运行

```bash
cd ~/workspace/my_robot

./build.sh            # 清理 + 构建全部 + 验证包可见
./run.sh              # 运行主节点（需先构建过）
./build_and_run.sh    # 构建并直接运行

# 分档构建
./make.sh lib                 # 只编译各库（跳过 my_robot_project / my_robot_bringup）
./make.sh core mapping_lib    # 单独编译某个库及其依赖
./make.sh main                # 编译 my_robot_project + my_robot_bringup 并运行
```

脚本会从**自身所在位置**推导工作空间根目录，因此可以从任意目录调用。

手动构建等价于：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run my_robot_project main_node
```

> ⚠️ source 顺序必须是**先 ROS、后工作空间**，反了工作空间的路径会被覆盖掉。

主节点启动三个节点：`/sensor_node`（订阅 `/scan`、`/odom`、`/imu` 并缓存最新数据）、
`/mapping_node`（消费缓存数据建图，发布 `/map`）和 `/navigation_node`（订阅 `/map`、
`/goal_pose`，发布 `/plan` 与 `/cmd_vel`）。三者共用一个 `MultiThreadedExecutor`。

## 仿真与传感器自检（第一阶段）

### 一键启动

```bash
./build.sh
./sim.sh                          # 默认 TB4 Lite + Gazebo GUI + 主节点
./sim.sh headless:=true
./sim.sh rviz:=true
./sim.sh --show-args              # 查看全部 launch 参数
```

`sim.sh` 内部会先 source ROS 与 `install/setup.bash`，无需手动处理环境。
手动启动等价于：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch my_robot_bringup bringup.launch.py        # 仿真 + 主节点
ros2 launch my_robot_bringup sim_turtlebot4.launch.py # 只起 TB4 仿真
```

常用 launch 参数：

| 参数                              | 默认                              | 说明                                                                                                                              |
| --------------------------------- | --------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| `tb4_model`                     | `lite`                          | TB4 型号：`lite` / `standard`                                                                                                 |
| `world`                         | 本包 `worlds/room_world.world`  | world 文件绝对路径                                                                                                                |
| `headless`                      | `false`                         | `true` 时只起 Gazebo server（无 GUI）                                                                                           |
| `rviz`                          | `false`                         | 同时启动 RViz2                                                                                                                    |
| `real_time_factor`              | `2.0`                           | 仿真速度倍率：launch 复制 world 到 `/tmp` 并改写 `<real_time_factor>`；`1.0` 为实时。本机实测 2.0 可稳定跑到约 1.8–2.0 RTF |
| `x_pose` / `y_pose` / `yaw` | `-3.5` / `2.0` / `0.0`      | 初始位姿，默认在 Room A                                                                                                           |
| `software_rendering`            | `false`                         | `true` 时强制 Mesa 软件渲染（llvmpipe）；默认走 WSL d3d12 硬件渲染（作用于 GUI/RViz）                                           |
| `gpu_adapter`                   | `NVIDIA`                        | WSL d3d12 使用的显卡名（`MESA_D3D12_DEFAULT_ADAPTER_NAME`），可改 `AMD`，留空由 Mesa 选默认                                   |
| `lidar_source`                  | `raycast`                       | `raycast`=静态 world CPU 射线投射；`native`=gz 原生 gpu_lidar，支持动态障碍                                                  |
| `explore`                       | `false`                         | 启动前沿自动探索                                                                                                                  |
| `mapping_backend`               | `odom_grid`                     | 建图后端：`odom_grid` / `slam_toolbox` / `custom_slam`                                                                      |
| `slam_params_file`              | 本包 `config/slam_toolbox.yaml` | slam_toolbox 参数文件                                                                                                             |

### 测试环境

`room_world.world` 是一个 10 m × 8 m、四室 + 走廊的室内场景，门洞宽 1 m，
全部用简单 box 搭建，不依赖 Fuel，离线可用。默认出生点在 Room A `(-3.5, 2.0)`。

### 传感器话题

默认 TB4 Lite 仿真下（实测）：

| 话题                       | 类型                          | 频率（实测）             | 说明                                                                                                 |
| -------------------------- | ----------------------------- | ------------------------ | ---------------------------------------------------------------------------------------------------- |
| `/scan`                  | `sensor_msgs/msg/LaserScan` | ≈10 Hz | 默认 `raycast`：`world_lidar` 720 点 CPU 射线投射；`lidar_source:=native` 时是 gz 原生 gpu_lidar（640 点），能看动态障碍；frame `rplidar_link` |
| `/odom`                  | `nav_msgs/msg/Odometry`     | ≈62 Hz                  | `diff_drive_controller` 发布，同时广播 `odom→base_link`                                         |
| `/imu`                   | `sensor_msgs/msg/Imu`       | ≈62 Hz                  | Create3 IMU，bridge 里补的一条 gz 桥                                                                 |
| `/oakd/rgb/preview/image_raw` | `sensor_msgs/msg/Image` | ≈30 Hz                | OAK-D RGB，320×240，frame `oakd_rgb_camera_optical_frame`                                      |
| `/oakd/rgb/preview/depth` | `sensor_msgs/msg/Image`     | ≈30 Hz                  | OAK-D 深度图（与 RGB 同一传感器）                                                                  |
| `/oakd/rgb/preview/depth/points` | `sensor_msgs/msg/PointCloud2` | ≈30 Hz          | 深度点云                                                                                             |
| `/oakd/rgb/preview/camera_info` | `sensor_msgs/msg/CameraInfo` | ≈30 Hz            | 相机内参                                                                                             |
| `/joint_states`、`/tf` | —                            | 运行中                   | 由 `joint_state_broadcaster` / `diff_drive_controller` 直接发布                                  |
| `/clock`                 | `rosgraph_msgs/msg/Clock`   | —                       | 由 Gazebo 提供                                                                                       |

`/cmd_vel` 的类型是 **`geometry_msgs/msg/TwistStamped`**，
`navigation_lib` 的发布类型与之匹配。

TB4 模型的裁剪与仿真适配都集中在
[scripts/tb4_urdf.py](src/my_robot_bringup/scripts/tb4_urdf.py) 和
[urdf/](src/my_robot_bringup/urdf/) 里，主要做了：

- **激光不再用 gz 的 `gpu_lidar`**：早期 llvmpipe 下它会连续几十秒只输出
  `inf`，导航只能停车；现在默认虽已走 d3d12 硬件渲染，TB4 仍保留 CPU
  合成扫描以保证确定性（想恢复原版雷达见本节末尾）。激光由
  [scripts/world_lidar.py](src/my_robot_bringup/scripts/world_lidar.py)
  解析 world 里的静态 box 墙，并结合 Gazebo 真值位姿 `/sim_ground_truth_pose`
  做 CPU 2D 射线投射，稳定发布 `/scan`（10 Hz、720 点/0.5°、0.164–12 m、
  frame `rplidar_link`）。
  - 这是仿真专用做法：只对当前这个由 box 墙组成的 world 有效；
  - 合成扫描按 `robot_description` 解析出的激光安装外参输出（数据在
    `rplidar_link` 系，包含安装平移），模型 rpy 改变时自动适配；
  - **动态环境**（运行中新增/移动障碍）必须用 `lidar_source:=native`：
    保留官方 RPLIDAR `gpu_lidar`（10 Hz、640 点、12 m），经 `/scan_raw` +
    `scan_filter` 发布 `/scan`，frame 统一成 `rplidar_link`。`raycast` 方式
    启动时只解析一次静态 world，看不到运行时障碍。
- **OAK-D 相机已恢复**：`rgbd_camera`（30 Hz、320×240），由 gz Sensors
  渲染，桥接到 `/oakd/rgb/preview/image_raw`、`depth`、`depth/points`、
  `camera_info`。早期 llvmpipe 下相机会让 Ogre 段错误、所以曾裁掉；
  现在 gz server 走 d3d12 硬件渲染，已重新启用。只有硬件 GL 不可用、
  Mesa 退回 llvmpipe 时相机才可能不稳定。
- 去掉所有 `gpu_lidar`（RPLIDAR + 悬崖 + 红外）和 Create3 自带的模型级
  Sensors 插件（它和 world 的 Sensors 系统重复）。
- `odom_grid` 建图**不再把 inf 射线标成最大量程的空闲区域**，
  导航在激光缺失/过期时停车、缺失扇面按受阻处理。这样即使以后换回
  gz 雷达，坏帧也不会擦墙或让机器人盲开。
- `SensorNode` 也会丢弃全 inf / 全 range_min 的坏帧（双保险）。

> 想在有 3D 加速的机器上重新用 gz 原版雷达：把 `tb4_urdf.py` 里的
> `KEEP_LIDARS` 改回 `{'rplidar'}`，在 launch 里恢复 `/scan_raw` 桥接和
> `scripts/scan_filter.py` 即可；这些文件都还保留着。

### 自检

不启动主节点，单独确认传感器是否正常：

```bash
ros2 run sensor_interface_lib sensor_monitor
```

会打印每类数据的第一帧信息，以及每 5 秒的接收速率统计。
`main_node` 里的 `SensorNode` 使用同一套订阅逻辑，只缓存最新一帧供建图/导航取用。

### 渲染说明（WSL2 / D3D12 硬件加速）

当前开发机是 WSL2（Ryzen 7 9700X，8 核 16 线程 / 15 GB / RTX 4070 Ti SUPER）。
WSL 的 Mesa 默认会选 **llvmpipe**，必须显式 `GALLIUM_DRIVER=d3d12` 才会走
D3D12 → GPU（WSLg 的已知行为，见
[microsoft/wslg#1332](https://github.com/microsoft/wslg/issues/1332)）。
launch 默认会自动设置：

- `GALLIUM_DRIVER=d3d12` + `MESA_LOADER_DRIVER_OVERRIDE=d3d12`
- `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`（对应 `gpu_adapter` 参数；不设时
  Mesa 在本机会选默认的 AMD 核显）

实测 `glxinfo -B`：`D3D12 (NVIDIA GeForce RTX 4070 Ti SUPER)`、OpenGL 4.6、
`Accelerated: yes`。Gazebo GUI 和 RViz 都会加载 `libd3d12`，RViz 的空闲
CPU 从 llvmpipe 下约 109% 降到约 0.1%（有地图数据时约 40%）。

- **TB4**：激光仍由 CPU 射线投射，但 server 端现在要渲染 OAK-D
  `rgbd_camera`，所以 gz server 也带 d3d12 环境；gz GUI / RViz 的
  `software_rendering` 单独控制。
- **软件渲染回退**：`software_rendering:=true` 会设 `LIBGL_ALWAYS_SOFTWARE=1`
  走 llvmpipe（旧 VM 或驱动不可用时用）。
- RViz 的 Map 显示在 Mesa 下仍会报 `indexed_8bit_image` 的 GLSL 链接错误
  （d3d12 和 llvmpipe 都会出现），这是 RViz/Mesa 的已知问题，不影响建图与
  导航数据；需要对照时可切 `software_rendering:=true`。
- CPU 有余量（16 线程），仿真默认以 `real_time_factor:=2.0` 运行；
  GUI + RViz + 自动探索一起跑仍可用 `headless:=true rviz:=true` 进一步省资源。

## 建图（第二阶段）：可插拔后端

`mapping_lib` 通过统一接口 `MappingBackend`
（[mapping_backend.h](src/mapping_lib/include/mapping/mapping_backend.h)）支持多种后端，
由参数 `mapping_backend` 选择：

```bash
./sim.sh rviz:=true                                    # 默认 odom_grid
./sim.sh mapping_backend:=slam_toolbox rviz:=true      # 外部 slam_toolbox（扫描匹配 + 回环）
./sim.sh mapping_backend:=custom_slam rviz:=true       # 自研 SLAM 占位（待实现）
```

接口只有 `init(node, sensor)`、`getMap()`、`ready()`、`mapFrame()`。
自研后端自己发布 `/map`；外部 SLAM 后端由独立节点发布，`mapping_lib` 只订阅缓存。
所有后端都把地图放在 `map` 坐标系下：`odom_grid` 广播静态恒等 `map -> odom`，
`slam_toolbox` 自己发布动态 `map -> odom`。

### odom_grid（默认，自研）

- 数据流：`/scan` + `/odom` → log-odds 逆传感器模型 → Bresenham 射线投射 → `/map`
- 扫描点按 `scan.header.frame_id` 经 TF 变换到里程计基座系，支持任意 RPLIDAR
  安装偏航/平移；TF 不可用时跳过该帧并告警，不会用错角度建图
- 地图 400 × 400 格、0.05 m/格（20 m × 20 m），原点 `(-10, -10)`，QoS transient local
- 地图 frame=`map`，同时发布静态 `map -> odom`（纯里程计建图没有定位修正）
- 每 5 秒打印已处理帧数与空闲/占据格数

参数（`mapping_node`）：

| 参数                                | 默认                  | 说明                          |
| ----------------------------------- | --------------------- | ----------------------------- |
| `resolution`                      | `0.05`              | 栅格分辨率（m）               |
| `width` / `height`              | `400` / `400`     | 栅格尺寸（格）                |
| `origin_x` / `origin_y`         | `-10.0` / `-10.0` | 地图左下角在 odom 中的位置    |
| `map_topic`                       | `/map`              | 发布话题                      |
| `map_frame` / `odom_frame`      | `map` / `odom`    | 坐标系                        |
| `free_log_odds`                   | `-0.45`             | 空闲更新量                    |
| `occupied_log_odds`               | `0.9`               | 占据更新量                    |
| `min_log_odds` / `max_log_odds` | `-3.0` / `3.5`    | log-odds 截断范围             |
| `occupied_threshold`              | `0.4`               | 占据/空闲判定阈值             |
| `update_rate` / `publish_rate`  | `20` / `2`        | 建图处理 / 地图发布频率（Hz） |

### slam_toolbox（外部 SLAM，已接入）

`mapping_backend:=slam_toolbox` 时，bringup 会启动
`slam_toolbox/async_slam_toolbox_node`，配置在
[slam_toolbox.yaml](src/my_robot_bringup/config/slam_toolbox.yaml)：

- 输入 `/scan` + TF（`odom -> base_footprint -> base_scan`）
- 输出 `/map` 和动态 `map -> odom`，含扫描匹配、回环检测、位姿图优化
- 地图会裁剪到已知区域；探索器把“栅格越界”也当作未知边界
- `mapping_lib` 的 `SlamToolboxBackend` 只订阅 `/map` 缓存，对外接口与 odom_grid 一致
- 启动顺序：先等第一帧 `/scan`，再由带重试的脚本 configure/activate；高负载下
  官方 launch 的一次性生命周期激活可能超时，节点会停在 inactive
- `minimum_travel_distance` / `minimum_travel_heading` 设为 `0.05`：机器人移动
  5 cm / 0.05 rad 后建一个节点。全 `0` 会把每帧都建成节点，里程计的小误差更容易
  累积成墙体双线；启动阶段如果机器人完全不动，地图会保持 0×0（动起来就开始建图）
- `loop_search_maximum_distance` 从 3 m 放宽到 6 m：房间只有 10 m × 8 m，3 m
  搜索半径常常够不到回环
- 自动降速：`mapping_backend:=slam_toolbox` 时 bringup 会把导航速度限制为
  **0.15 m/s / 0.5 rad/s**（和 TB4 odom_grid 相同）。更低速度会明显拖慢探索，
  只有在确实需要压匹配残差时再手动降到 0.10/0.35

> slam_toolbox 是“轮式 odom 预测 + 扫描匹配”的图优化 SLAM。仿真的轮子在转弯/
> 门口仍会打滑，odom 与真值会差出几十厘米；扫描匹配能把大部分修正回来，但
> 5 cm 分辨率下 1–2 格残差看起来就是“轻微双线”。要彻底干净只能用真值 odom
> （那就不是 SLAM 了）。

> slam_toolbox 刚启动时地图来自少量扫描，射线之间会有细小的未知缝隙。
> 导航允许未知格通行（`unknown_penalty` 加代价），配合激光安全距离，
> 机器人可以先动起来把地图补全。

> **叠图/墙体双线排查**：最常见原因是同时跑了两个仿真实例——两个 `/map`
> 和两个 `map -> odom` 会一起发布。`sim.sh` 启动前会检查并拒绝重复启动。
> 其次是 SLAM 扫描匹配失败：快速原地转向时相邻两帧转过的角度太大，
> 已把 `max_angular_speed` 降到 0.9 rad/s。仍出现双线时用 `headless:=true`
> 提高实时因子，或临时降低 `max_linear_speed` / `max_angular_speed`。

### custom_slam（自研 SLAM 占位）

接口骨架在 [custom_slam_backend.cpp](src/mapping_lib/src/custom_slam_backend.cpp)，
后续在这里实现扫描匹配 / 回环 / 位姿图优化，并发布 `/map` 与 `map -> odom`。
当前选中该后端会打印警告且不产生地图。

### 查看地图

```bash
./sim.sh rviz:=true
ros2 run sensor_interface_lib sensor_monitor    # 另开终端看传感器
```

RViz 的 Map display 已默认打开，Fixed Frame 是 `map`。

### 保存地图

地图只存在于 `/map` 话题里，**仿真退出后就没有了**，需要保存成文件：

```bash
./save_map.sh                    # maps/room_map.pgm + room_map.yaml
./save_map.sh maps/house_2       # 自定义输出前缀
```

`save_map.sh` 必须在仿真/建图运行时执行（脚本会检查 `/map` 话题）。
输出是 nav2 标准的 PGM + YAML，后续可以用 `nav2_map_server` 的 map_server 加载。
地图坐标系是 `map`。

### 从灰度地图生成 Gazebo world

保存下来的 PGM/YAML 可以直接还原成 Gazebo 环境（box 墙），脚本会做去噪、补 1 格墙缝、
补外墙、合并墙段和最小墙厚等精修：

```bash
python3 src/my_robot_bringup/scripts/map_to_world.py \
  maps/room_map_1126.yaml \
  -o src/my_robot_bringup/worlds/room_world_from_map.world \
  --close-outer --min-thickness 0.10 \
  --preview /tmp/room_world_from_map.png
```

- `--spawn-x/-y` 默认 `-3.5 / 2.0`，表示地图原点 `(0,0)` 对应默认出生点，
  生成的 world 坐标和 `room_map_1126`、AMCL 初始位姿 `(0,0,0)` 对齐；
- `--close-outer`：沿地图外接矩形补一圈外墙，补掉探索边缘没观测到的缺口；
- `--min-thickness 0.10`：墙至少 10 cm 厚；设 `0` 保持地图原始厚度；
- `--preview`：输出墙线叠加图，方便检查；
- 任意灰度图也可以：加 `--resolution / --origin-x / --origin-y`。

生成后启动：

```bash
./sim.sh world:=$PWD/src/my_robot_bringup/worlds/room_world_from_map.world rviz:=true
```

配合静态地图导航：

```bash
./sim.sh mapping_backend:=custom_slam rviz:=true \
  world:=$PWD/src/my_robot_bringup/worlds/room_world_from_map.world

ros2 launch my_robot_bringup localization.launch.py \
  map_file:=$PWD/maps/room_map_1126.yaml
```

生成的 world 是普通 SDF，可以继续手工改墙/门洞；重新运行脚本会覆盖。

如果想先按“每个 occupied 栅格一个 box”的最直白方式验证：

```bash
python3 src/my_robot_bringup/scripts/map_to_world.py \
  maps/room_map_1126.yaml --voxel --wall-height 2.2 \
  -o src/my_robot_bringup/worlds/room_world_voxel.world
```

这张图有 1733 个占据格，生成 1733 个 box。Gazebo 能正常加载，但当前
`world_lidar` 是 Python 逐 box 射线投射：720 射线 × 1733 box，实测扫描频率会
从 10 Hz 掉到约 **1.5 Hz**，不适合实时建图/导航，只适合快速看几何。
精修合并版（19 个 box）可以跑满 10 Hz。要保留逐格世界又跑实时，需要优化
`world_lidar`（栅格/空间索引）或合并碰撞体。

### 加载地图 + 定位（AMCL）

静态地图导航用 AMCL 做定位。启动文件会自动起 `map_server` + `amcl`，
并依次 configure/activate，不需要手动点 lifecycle：

```bash
# 终端 1：不建图的仿真
./sim.sh mapping_backend:=custom_slam rviz:=true

# 终端 2：加载地图 + AMCL
ros2 launch my_robot_bringup localization.launch.py \
  map_file:=$PWD/maps/room_map_1126.yaml
```

- AMCL 参数在 [config/amcl.yaml](src/my_robot_bringup/config/amcl.yaml)：
  `likelihood_field`、60 束激光、`sigma_hit=0.15`、`update_min_d/a=0.10`、
  3000 粒子。改完重启启动文件即可（symlink-install 不用重新编译）。
- 默认初始位姿 `(0,0,0)`，只适用于“仿真刚出生、还没动过”的情况。
  机器人已经动过时：

  ```bash
  ros2 launch my_robot_bringup localization.launch.py \
    map_file:=$PWD/maps/room_map_1126.yaml set_initial_pose:=false
  ```

  然后在 RViz 里点一次 **2D Pose Estimate**；或者直接传
  `initial_x:=... initial_y:=... initial_yaw:=...`。
- 同一时刻只能有一个 `/map` 发布者和一个 `map→odom` 发布者：
  跑 AMCL 时不要同时跑 slam_toolbox、静态 `map→odom` 或另一个 map_server。
- 真机：`use_sim_time:=false`。

### 自动探索建图

不想手动遥控时，加 `explore:=true`：

```bash
./sim.sh explore:=true rviz:=true
./sim.sh mapping_backend:=slam_toolbox explore:=true rviz:=true    # 用 SLAM 后端探索
```

`frontier_explorer` 节点会：

1. 在 `/map` 中找“本身空闲、8 邻域有未知格或越界”的前沿，按 8 邻接聚类；
2. 过滤小簇、离墙太近（`goal_clearance`）以及黑名单内的格子；
3. 优先选离机器人至少 `min_target_distance`（默认 2.5 m）的边界格，发 `/goal_pose`；
4. 到达后等 0.5 s 让地图更新；8 s 内没有靠近目标 0.15 m（或超过 180 s 总时限）则拉黑该点；
5. 没有可用边界时打印“探索完成”并停止。

RViz 中 `/frontiers` 显示绿色候选边界点，红色球是当前探索目标，`/plan` 是导航路径。
节点参数：`min_frontier_size`、`min_known_cells`、`min_target_distance`（默认 2.5 m）、
`heading_weight`（默认 0.6，越大会更倾向于保持当前朝向）、`goal_clearance`、
`goal_reached_distance`、`goal_timeout`、`progress_timeout`、`cooldown`、`blacklist_radius`、
`explore_period`。

实测（odom_grid）：从 Room A 出生点出发，自动探索四个房间 + 走廊约 8 分钟
（早期 VMware 软渲染环境）后打印“探索完成”；最终地图约 3 万空闲栅格、2.4 千占据栅格，
全程 odom 与 Gazebo 真值漂移约 3 cm。把 VM 调到 8 vCPU 后，软渲染下也能接近实时。

> 自动探索和键盘遥控都会发 `/cmd_vel`，不要同时使用。
>
> Gazebo GUI 和 RViz 仍会占用一部分渲染资源。追求建图速度时用 `headless:=true`，
> 需要看地图时再加 `rviz:=true`。

当前限制：odom_grid 不做扫描匹配/回环（仿真里程计足够准）；slam_toolbox 后端
在狭窄走廊里的自动探索目标仍可能超时，需要继续调参。

## 栅格导航（第三阶段）

`navigation_lib` 基于 `/map` 做全局规划与路径跟踪，数据流：

```
/map ──> 障碍膨胀 ──> A* ──> /plan (nav_msgs/Path)
/goal_pose ─────────────────┘
/odom ──> TF(map->odom) ──> 路径跟踪 ──> /cmd_vel (geometry_msgs/TwistStamped)
```

- 障碍按 `robot_radius` 膨胀，8 邻接 A*，禁止斜穿墙角
- 未知栅格可通行，但按 `unknown_penalty` 加代价；目标是障碍/未知区时自动吸附到最近可通行格
- 机器人位姿通过 TF 从 `odom` 变换到地图的 `map` 系（odom_grid 用静态恒等变换，slam_toolbox 用动态变换）
- 路径做视线简化，跟踪时按 `lookahead_distance` 选取前视点
- 航向误差大于 0.6 rad 时原地转向，接近目标自动减速
- 每 `replan_period` 秒重规划一次，到达 `goal_tolerance` 内判定成功并停车
- 激光前向安全距离内只转向不前进，防止顶着墙走导致里程计漂移
- 激光数据缺失或过期超过 1 s 时直接停车等待（TB4 软渲染下雷达会间歇性丢帧，
  不能拿旧扫描“盲开”）
- 前方/后方扇面完全没有有效回波时按“受阻”处理，不把缺失扇面当成空旷

发目标（RViz 里用 **2D Goal Pose** 工具，或命令行）：

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

导航参数（在 `navigation_node` 上声明）：

| 参数                                                | 默认                                      | 说明                                                             |
| --------------------------------------------------- | ----------------------------------------- | ---------------------------------------------------------------- |
| `robot_radius`                                    | `0.25`                                  | 障碍膨胀半径（m）                                                |
| `start_clear_radius`                              | `0.30`                                  | 规划时放行机器人附近这段膨胀区（脱困）                           |
| `safety_distance`                                 | `0.40`                                  | 激光前向安全距离，太近只转向不前进                               |
| `slow_distance`                                   | `1.00`                                  | 前方障碍小于此距离时线性减速（m）                                |
| `unknown_penalty`                                 | `2.0`                                   | 未知格额外代价倍数（0 表示与空闲同价）                           |
| `goal_tolerance`                                  | `0.15`                                  | 到达判定距离（m）                                                |
| `max_linear_speed` / `max_angular_speed`        | `0.30` / `0.9`                        | 节点默认；bringup 对 TB4 强制 0.15 / 0.5（更重、激光有效帧率低） |
| `lookahead_distance`                              | `0.32`                                  | 前视距离（m）                                                    |
| `control_rate`                                    | `20.0`                                  | 控制频率（Hz）                                                   |
| `replan_period`                                   | `1.0`                                   | 重规划周期（s）                                                  |
| `goal_search_radius`                              | `1.5`                                   | 目标吸附搜索半径（m）                                            |
| `nav_map_topic`                                   | `/map`                                  | 输入地图                                                         |
| `goal_topic` / `plan_topic` / `cmd_vel_topic` | `/goal_pose` / `/plan` / `/cmd_vel` | 接口话题                                                         |

实测（四室环境）：从出生点导航到 Room A 内的 `(1.0, 0.0)`，以及穿过 1 m 门洞到走廊
`(0.5, -2.2)`，均能规划并到达；后者在终点前自动旋转对准门洞。

当前限制：没有动态避障和恢复行为（卡住时需要重新发目标）；未知格是“乐观可通行”，
只靠激光安全距离兜底，不做完整的局部代价地图。

> ⚠️ 里程计依赖轮子不打滑。如果控制层持续顶着墙走，仿真里程计会快速漂移并毁掉地图
> （TB4 仿真里实测过被顶墙后 odom 偏出 6 m）。为此做了三层保护：激光前向安全距离
> （`safety_distance`）、激光数据过期即停车、以及 TB4 默认 0.15 m/s / 0.5 rad/s 的低速。
> 正常探索时 odom 与 Gazebo 真值误差约 10 cm/几米。

## 注意事项

- **`gz` 命令依赖 ROS 环境**：Gazebo 是作为 `ros-jazzy-ros-gz` 的 vendor 包装在
  `/opt/ros/jazzy/opt/` 下的，不在系统 PATH 中，需先 `source /opt/ros/jazzy/setup.bash`。
  **不要**再从 OSRF 源安装独立的 `gz-harmonic`，会与 vendored 版本冲突。
- **渲染**：WSL2 上 Mesa 默认选 llvmpipe，launch 默认设置
  `GALLIUM_DRIVER=d3d12` + `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 走 GPU；
  传 `software_rendering:=true` 可回退到软件渲染。两种模式不要混用，
  否则 `/scan` 可能没有数据。
- 退出仿真后若有残留的 `gz sim` 进程，**不要**用 `pkill -f 'gz sim'` ——
  这个模式会匹配到执行它的那条 shell 命令本身，把自己的终端一起杀掉。
  先列 PID 再按 PID 杀：
  ```bash
  ps -eo pid,cmd --no-headers | grep 'gz sim' | grep -v grep | awk '{print $1}' | xargs -r kill
  ```

## 项目进度

- [X] 第一阶段：机器人模型 + 环境加载 + 传感器数据接收
- [X] 第二阶段：占据栅格建图（`mapping_lib`，发布 `/map`）
- [X] 建图后端抽象 + slam_toolbox 接入（`mapping_backend:=slam_toolbox`）
- [X] 第三阶段：栅格导航（`navigation_lib`，A* + 路径跟踪）
- [X] 附加：前沿自动探索（`frontier_explorer`，`explore:=true`）
- [X] 仿真机器人只保留 TurtleBot 4 Lite
- [ ] 第四阶段：房间分区 + 拓扑图（`room_segment_lib`、`my_robot_msgs`）
