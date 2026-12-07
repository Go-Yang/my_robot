#!/usr/bin/env python3
"""启动 Gazebo Sim + TurtleBot 4（官方 Clearpath 模型）。

默认使用 TB4 Lite，在 room_world.world 里出生。复用官方
turtlebot4_description / irobot_create_gz_bringup / irobot_create_nodes
组件，但只桥接本项目需要的话题：

    /scan   RPLIDAR A1M8（由 world_lidar.py 合成，gz -> ROS）
    /imu    Create3 IMU（gz -> ROS，上游默认没有桥）
    /oakd/rgb/preview/{image_raw,depth,depth/points,camera_info}
            OAK-D RGB-D（gz -> ROS）
    /clock

/odom、/tf、/joint_states 由 gz_ros2_control 的 diff_drive_controller /
joint_state_broadcaster 直接发布，不经过 ros_gz_bridge。

用法：
    ros2 launch my_robot_bringup sim_turtlebot4.launch.py
    ros2 launch my_robot_bringup sim_turtlebot4.launch.py headless:=true rviz:=true
    ros2 launch my_robot_bringup sim_turtlebot4.launch.py tb4_model:=standard
    ros2 launch my_robot_bringup sim_turtlebot4.launch.py lidar_source:=native

镜子反射测试：
    ros2 launch my_robot_bringup sim_turtlebot4.launch.py \\
        world:=$(ros2 pkg prefix my_robot_bringup)/share/my_robot_bringup/worlds/mirror_test.world
    # max_bounce:=0 关闭反射，mirror_reflectivity:=0.5 覆盖所有镜子的反射率
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    Shutdown,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

ROBOT_NAME = 'turtlebot4'


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _read_world_name(world_path: str) -> str:
    """从 SDF world 文件里取 <world name="...">，gz 话题路径要用它。"""
    try:
        with open(world_path, 'r', errors='replace') as world_file:
            text = world_file.read()
    except OSError:
        return 'room_world'

    match = re.search(r'<world\b[^>]*\bname\s*=\s*"([^"]+)"', text)
    if match is None:
        match = re.search(r"<world\b[^>]*\bname\s*=\s*'([^']+)'", text)
    return match.group(1) if match else 'room_world'


def _world_with_real_time_factor(world_path: str, value: str) -> str:
    """返回一份改过 <real_time_factor> 的临时 world。

    Gazebo Sim 没有命令行参数能直接指定仿真速度，只能改 world 里的
    <real_time_factor>。这里复制到 /tmp 再改，不动原文件；几何完全一致，
    world_lidar.py 也可以直接解析这份副本。
    """
    try:
        rtf = float(value)
    except (TypeError, ValueError):
        raise RuntimeError(f'real_time_factor 不是数字：{value}')
    if rtf <= 0.0:
        raise RuntimeError('real_time_factor 必须大于 0')
    if abs(rtf - 1.0) < 1e-9:
        return world_path

    try:
        with open(world_path, 'r', errors='replace') as world_file:
            text = world_file.read()
    except OSError as exc:
        raise RuntimeError(f'读不到 world 文件：{world_path}') from exc

    new_text, count = re.subn(
        r'(<real_time_factor>)[^<]*(</real_time_factor>)',
        r'\g<1>' + f'{rtf:g}' + r'\g<2>', text)
    if count == 0:
        raise RuntimeError(
            f'{world_path} 里没有 <real_time_factor>，无法设置仿真速度')

    fd, tmp_path = tempfile.mkstemp(
        prefix=f'my_robot_{os.path.basename(world_path)}_', suffix='.world')
    with os.fdopen(fd, 'w') as tmp_file:
        tmp_file.write(new_text)
    return tmp_path


def _gpu_render_env(software_rendering: bool, gpu_adapter: str) -> dict:
    """返回显示进程的 GL 环境变量。

    WSL2 的 Mesa 默认选 llvmpipe，必须显式 GALLIUM_DRIVER=d3d12 才会走
    GPU（D3D12 后端）；有 /dev/dxg 就说明是 WSL。原生的 Linux/VMware 上
    不设 d3d12，交给 Mesa 自己选。gpu_adapter 对应
    MESA_D3D12_DEFAULT_ADAPTER_NAME，留空则由 Mesa 选默认显卡。
    """
    if software_rendering:
        return {'LIBGL_ALWAYS_SOFTWARE': '1'}
    if not os.path.exists('/dev/dxg'):
        return {}
    env = {
        # 显式指定 0，覆盖外层可能残留的 LIBGL_ALWAYS_SOFTWARE=1
        'LIBGL_ALWAYS_SOFTWARE': '0',
        'GALLIUM_DRIVER': 'd3d12',
        'MESA_LOADER_DRIVER_OVERRIDE': 'd3d12',
    }
    if gpu_adapter:
        env['MESA_D3D12_DEFAULT_ADAPTER_NAME'] = gpu_adapter
    return env


def _launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory('my_robot_bringup')
    tb4_description_dir = get_package_share_directory('turtlebot4_description')
    create_description_dir = get_package_share_directory('irobot_create_description')
    create_gz_bringup_dir = get_package_share_directory('irobot_create_gz_bringup')

    world_arg = LaunchConfiguration('world').perform(context)
    world = _world_with_real_time_factor(
        world_arg, LaunchConfiguration('real_time_factor').perform(context))
    world_name = _read_world_name(world_arg)
    model = LaunchConfiguration('tb4_model').perform(context)
    headless = _as_bool(LaunchConfiguration('headless').perform(context))
    gui_follow = _as_bool(LaunchConfiguration('gui_follow').perform(context))
    start_rviz = _as_bool(LaunchConfiguration('rviz').perform(context))
    software_rendering = _as_bool(
        LaunchConfiguration('software_rendering').perform(context))
    gpu_adapter = LaunchConfiguration('gpu_adapter').perform(context)
    lidar_source = LaunchConfiguration('lidar_source').perform(context)
    if lidar_source not in ('raycast', 'native'):
        raise RuntimeError(
            f"lidar_source 只能是 'raycast' 或 'native'，收到：{lidar_source}")
    native_lidar = lidar_source == 'native'
    max_bounce = LaunchConfiguration('max_bounce').perform(context)
    mirror_reflectivity = LaunchConfiguration(
        'mirror_reflectivity').perform(context)
    x_pose = LaunchConfiguration('x_pose').perform(context)
    y_pose = LaunchConfiguration('y_pose').perform(context)
    yaw = LaunchConfiguration('yaw').perform(context)
    z_pose = str(float(LaunchConfiguration('z_pose').perform(context)) - 0.0025)

    # Gazebo 通过 GZ_SIM_RESOURCE_PATH 解析 package:// 网格；官方包要求把
    # share 目录本身（包的上一级）加进来。
    resource_path = os.pathsep.join(
        path for path in (
            os.path.dirname(tb4_description_dir),
            os.path.dirname(create_description_dir),
            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ) if path
    )

    imu_gz_topic = (
        f'/world/{world_name}/model/{ROBOT_NAME}'
        '/link/imu_link/sensor/imu/imu')
    oakd_gz_topic = (
        f'/world/{world_name}/model/{ROBOT_NAME}'
        '/link/oakd_rgb_camera_frame/sensor/rgbd_camera')
    rplidar_gz_topic = (
        f'/world/{world_name}/model/{ROBOT_NAME}'
        '/link/rplidar_link/sensor/rplidar/scan')

    create3_bridge_launch = os.path.join(
        create_gz_bringup_dir, 'launch', 'create3_ros_gz_bridge.launch.py')
    create3_nodes_launch = os.path.join(
        get_package_share_directory('irobot_create_common_bringup'),
        'launch', 'create3_nodes.launch.py')
    create3_gz_nodes_launch = os.path.join(
        create_gz_bringup_dir, 'launch', 'create3_gz_nodes.launch.py')

    # 用本包的模型副本（OAK-D 相机已恢复，见 xacro 头部说明）。
    # xacro 里的 package:// 网格仍从 turtlebot4_description 解析。
    urdf_path = os.path.join(
        bringup_dir, 'urdf', f'turtlebot4_{model}.urdf.xacro')
    if not os.path.isfile(urdf_path):
        raise RuntimeError(f'找不到 TurtleBot4 模型文件：{urdf_path}')
    # 包装脚本会去掉 gpu_lidar 传感器（改用 world_lidar 合成扫描）；
    # OAK-D 相机保留并由下面的 oakd_camera_bridge 桥接到 ROS。
    # 详见 tb4_urdf.py 头部说明。
    urdf_script = os.path.join(bringup_dir, 'scripts', 'tb4_urdf.py')
    world_lidar_script = os.path.join(
        bringup_dir, 'scripts', 'world_lidar.py')
    scan_filter_script = os.path.join(
        bringup_dir, 'scripts', 'scan_filter.py')

    urdf_cmd = ['python3 ', urdf_script, ' ']
    if native_lidar:
        urdf_cmd.append('--native-lidar ')
    urdf_cmd += ['xacro ', urdf_path, ' gazebo:=ignition']

    rviz_config = os.path.join(bringup_dir, 'rviz', 'my_robot.rviz')
    native_lidar_cond = IfCondition(PythonExpression(
        ["'", lidar_source, "' == 'native'"]))
    raycast_lidar_cond = IfCondition(PythonExpression(
        ["'", lidar_source, "' == 'raycast'"]))

    print(f'[sim_turtlebot4.launch] world={world_arg} (name={world_name}), '
          f'real_time_factor={LaunchConfiguration("real_time_factor").perform(context)}')
    if world != world_arg:
        print(f'[sim_turtlebot4.launch] 实际加载的临时 world（已改 RTF）：{world}')
    print(f'[sim_turtlebot4.launch] model={model}, '
          f'scan={lidar_source}, imu={imu_gz_topic}')
    print('[sim_turtlebot4.launch] OAK-D: /oakd/rgb/preview/'
          '{image_raw,depth,depth/points,camera_info}')
    if software_rendering:
        print('[sim_turtlebot4.launch] 渲染：软件（llvmpipe）')
    elif os.path.exists('/dev/dxg'):
        print(f'[sim_turtlebot4.launch] 渲染：WSL d3d12，显卡='
              f'{gpu_adapter or "Mesa 默认"}')
    else:
        print('[sim_turtlebot4.launch] 渲染：交给 Mesa 选择')

    # gz server 现在带 OAK-D rgbd_camera，需要 OpenGL 渲染；
    # WSL 下 Mesa 默认会选 llvmpipe，这里显式走 d3d12 硬件后端。
    # 显示进程（GUI/RViz）的环境仍由 software_rendering 单独控制。
    server_env = _gpu_render_env(False, gpu_adapter)

    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
    ]

    actions += [
        # Gazebo 服务端（-r 立即运行，-s 只起 server）
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', '-s', '-v', '2', world],
            name='gz_server',
            output='screen',
            additional_env=server_env,
            on_exit=Shutdown(),
        ),

        # 仿真时钟
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),

        # TB4 URDF -> /robot_description
        # 不要用官方 turtlebot4_description 的 robot_description.launch.py：
        # 它默认把 xacro 的 namespace 设成 robot_name（turtlebot4），
        # gz_ros2_control 会去等 /turtlebot4/robot_description，而
        # robot_state_publisher 在根命名空间，controller_manager 会一直
        # 初始化不了、/odom 没有发布者。这里自己起 RSP，namespace 留空。
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': Command(urdf_cmd),
            }],
        ),

        # /imu：官方 TB4 仿真没有桥 IMU，这里补一条。
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='imu_bridge',
            arguments=[
                imu_gz_topic + '@sensor_msgs/msg/Imu[gz.msgs.IMU',
            ],
            remappings=[(imu_gz_topic, 'imu')],
            output='screen',
        ),

        # OAK-D 相机桥：rgb / depth / camera_info；points 在下面单独桥接。
        # 对应官方 turtlebot4_gz_bringup 的 camera_bridge，只是话题名
        # 保持项目里常用的 /oakd/rgb/preview/*。
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='oakd_camera_bridge',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=[
                f'{oakd_gz_topic}/image'
                '@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{oakd_gz_topic}/depth_image'
                '@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{oakd_gz_topic}/camera_info'
                '@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ],
            remappings=[
                (f'{oakd_gz_topic}/image', 'oakd/rgb/preview/image_raw'),
                (f'{oakd_gz_topic}/depth_image', 'oakd/rgb/preview/depth'),
                (f'{oakd_gz_topic}/camera_info',
                 'oakd/rgb/preview/camera_info'),
            ],
        ),

        # Gazebo rgbd_camera 的 points 坐标实际是传感器坐标系
        # （x 前 / y 左 / z 上），但 header 默认写成 optical frame
        # （x 右 / y 下 / z 前），RViz 按 TF 变换会转 90°。
        # 单独桥接 points 并覆盖 frame；image/camera_info 仍保留 optical frame。
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='oakd_points_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'override_frame_id': 'oakd_rgb_camera_frame',
            }],
            arguments=[
                f'{oakd_gz_topic}/points'
                '@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            ],
            remappings=[
                (f'{oakd_gz_topic}/points',
                 'oakd/rgb/preview/depth/points'),
            ],
        ),

        # ---- 激光来源 ----
        # native：gz 原生 gpu_lidar（实时看到运行时新增/移动的障碍），
        #         经 /scan_raw + scan_filter 发布 /scan。
        # raycast：world_lidar.py 解析静态 world box/plane（只适合静态环境），
        #         带 <mirror> 标记的碰撞体做镜面反射。
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='lidar_bridge',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=[
                rplidar_gz_topic
                + '@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            ],
            remappings=[(rplidar_gz_topic, 'scan_raw')],
            condition=native_lidar_cond,
        ),

        ExecuteProcess(
            cmd=['python3', scan_filter_script,
                 '--ros-args', '-p', 'use_sim_time:=true',
                 '-p', 'input_topic:=/scan_raw',
                 '-p', 'output_topic:=/scan',
                 '-p', 'output_frame_id:=rplidar_link'],
            name='scan_filter',
            output='screen',
            condition=native_lidar_cond,
        ),

        ExecuteProcess(
            cmd=['python3', world_lidar_script,
                 '--ros-args', '-p', 'use_sim_time:=true',
                 '-p', f'world_file:={world}',
                 '-p', f'max_bounce:={max_bounce}',
                 '-p', f'mirror_reflectivity:={mirror_reflectivity}'],
            name='world_lidar',
            output='screen',
            condition=raycast_lidar_cond,
        ),

        # Create3 底盘桥接：cmd_vel、碰撞、悬崖/红外（motion_control 用）、
        # 底盘真值位姿。world 必须传对，否则 gz 话题路径前缀不匹配。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(create3_bridge_launch),
            launch_arguments={
                'world': world_name,
                'robot_name': ROBOT_NAME,
                'dock_name': 'standard_dock',
                'namespace': '',
                'use_sim_time': 'true',
            }.items(),
        ),

        # 等 server 就绪并生成机器人，避免 create 服务未注册导致失败。
        # 这台 VM 启动 gz server 偶尔要 4-5 s，留足时间。
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name='spawn_turtlebot4',
                    arguments=[
                        '-name', ROBOT_NAME,
                        '-x', x_pose,
                        '-y', y_pose,
                        '-z', z_pose,
                        '-Y', yaw,
                        '-topic', 'robot_description',
                    ],
                    output='screen',
                ),
            ],
        ),

        # gz_ros2_control 的 controller_manager 由模型里的插件加载，
        # 晚一点再起 spawner / motion_control，留出模型加载时间。
        TimerAction(
            period=8.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(create3_nodes_launch),
                    launch_arguments={
                        'namespace': '',
                        'gazebo': 'ignition',
                    }.items(),
                ),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(create3_gz_nodes_launch),
                    launch_arguments={
                        'robot_name': ROBOT_NAME,
                        'dock_name': 'standard_dock',
                    }.items(),
                ),
            ],
        ),

    ]

    # 只给 GUI / RViz 这两个**显示进程**设置 GL 环境，gz server 不带
    # LIBGL_ALWAYS_SOFTWARE=1（实测会让 GPU 雷达创建渲染场景段错误）。
    # 默认走 WSL 的 d3d12 后端：不显式设置 GALLIUM_DRIVER=d3d12 时 Mesa
    # 会一直选 llvmpipe；software_rendering:=true 则强制软件渲染。
    display_env = _gpu_render_env(software_rendering, gpu_adapter)

    if not headless:
        # 等 create（5 s 发起、约 6-7 s 完成）之后再起 GUI。
        # GUI 若先于机器人启动，Entity tree 在这种 900+ 个墙 box 的大场景里
        # 不会把后加入的 turtlebot4 补进树中（server 里模型是存在的）。
        actions.append(
            TimerAction(
                period=9.0,
                actions=[
                    ExecuteProcess(
                        cmd=['gz', 'sim', '-g', '-v', '2'],
                        name='gz_client',
                        output='screen',
                        additional_env=display_env,
                    ),
                ],
            )
        )

    # 地图生成的环境里，未知区域是 2.2 m 实心墙，默认相机很容易被墙挡住，
    # 看起来就像“机器人没生成”；explore 时机器人还会很快开出默认视野。
    # 这里在 GUI 启动后让相机 Follow turtlebot4，用户仍可右键停止跟随。
    if not headless and gui_follow:
        actions.append(
            TimerAction(
                period=14.0,
                actions=[
                    ExecuteProcess(
                        cmd=['bash', '-c',
                             'for i in $(seq 1 12); do '
                             'gz service -s /gui/follow '
                             '--reqtype gz.msgs.StringMsg '
                             '--reptype gz.msgs.Boolean '
                             '--timeout 2000 '
                             "--req 'data: \"turtlebot4\"' >/dev/null 2>&1 "
                             '&& { '
                             'gz service -s /gui/follow/offset '
                             '--reqtype gz.msgs.Vector3d '
                             '--reptype gz.msgs.Boolean '
                             '--timeout 2000 '
                             "--req 'x: 0, y: 0, z: 4'; break; }; "
                             'sleep 1; done'],
                        name='gui_follow',
                        output='screen',
                    ),
                ],
            )
        )

    if start_rviz:
        actions.append(
            TimerAction(
                period=8.0,
                actions=[
                    ExecuteProcess(
                        cmd=['rviz2', '-d', rviz_config,
                             '--ros-args', '-p', 'use_sim_time:=true'],
                        name='rviz2',
                        output='screen',
                        additional_env=display_env,
                    ),
                ],
            )
        )

    return actions


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory('my_robot_bringup'),
        'worlds',
        'room_world.world',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world', default_value=default_world,
            description='Gazebo world 文件的绝对路径'),
        DeclareLaunchArgument(
            'real_time_factor', default_value='2.0',
            description='仿真速度倍率（Gazebo real_time_factor），1.0 为实时；'
                        'world 会被复制到 /tmp 后改这个值'),
        DeclareLaunchArgument(
            'software_rendering', default_value='false',
            description='true 时 GUI/RViz 强制 Mesa 软件渲染（llvmpipe）；'
                        '默认走 WSL d3d12 硬件渲染'),
        DeclareLaunchArgument(
            'gpu_adapter', default_value='NVIDIA',
            description='WSL d3d12 使用的显卡名（MESA_D3D12_DEFAULT_ADAPTER_NAME），'
                        '如 NVIDIA / AMD；留空由 Mesa 选默认'),
        DeclareLaunchArgument(
            'lidar_source', default_value='raycast',
            choices=['raycast', 'native'],
            description='raycast=world_lidar 静态 box/plane 射线投射'
                        '（支持 <mirror> 镜面反射）；'
                        'native=gz 原生 gpu_lidar，支持动态障碍'),
        DeclareLaunchArgument(
            'max_bounce', default_value='1',
            description='镜面最多连续反射次数；0 关闭反射，1 可复现镜像幽灵点'),
        DeclareLaunchArgument(
            'mirror_reflectivity', default_value='-1.0',
            description='覆盖所有镜子的反射率（0~1）；-1 表示使用 SDF 里的 '
                        '<reflectivity>'),
        DeclareLaunchArgument(
            'tb4_model', default_value='lite',
            choices=['lite', 'standard'],
            description='TurtleBot4 型号：lite / standard'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true 时只启动 gz server，不启动 Gazebo GUI'),
        DeclareLaunchArgument(
            'gui_follow', default_value='true',
            description='true 时 GUI 相机自动 Follow turtlebot4'
                        '（仅非 headless 生效；右键可停止跟随）'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='true 时同时启动 RViz2'),
        DeclareLaunchArgument(
            'x_pose', default_value='-3.5',
            description='机器人初始 x 坐标（m）'),
        DeclareLaunchArgument(
            'y_pose', default_value='2.0',
            description='机器人初始 y 坐标（m）'),
        DeclareLaunchArgument(
            'z_pose', default_value='0.0',
            description='机器人初始 z 坐标（m）'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0',
            description='机器人初始朝向（rad）'),
        OpaqueFunction(function=_launch_setup),
    ])
