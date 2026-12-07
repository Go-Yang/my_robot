#!/usr/bin/env python3
"""一键启动仿真 + 本项目主节点。

    ros2 launch my_robot_bringup bringup.launch.py
    ros2 launch my_robot_bringup bringup.launch.py headless:=true rviz:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_dir = get_package_share_directory('my_robot_bringup')
    tb4_sim_launch = os.path.join(
        bringup_dir, 'launch', 'sim_turtlebot4.launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')
    tb4_model = LaunchConfiguration('tb4_model')
    world = LaunchConfiguration('world')
    lidar_source = LaunchConfiguration('lidar_source')
    max_bounce = LaunchConfiguration('max_bounce')
    mirror_reflectivity = LaunchConfiguration('mirror_reflectivity')
    real_time_factor = LaunchConfiguration('real_time_factor')
    headless = LaunchConfiguration('headless')
    gui_follow = LaunchConfiguration('gui_follow')
    rviz = LaunchConfiguration('rviz')
    software_rendering = LaunchConfiguration('software_rendering')
    gpu_adapter = LaunchConfiguration('gpu_adapter')
    explore = LaunchConfiguration('explore')
    mapping_backend = LaunchConfiguration('mapping_backend')
    slam_params_file = LaunchConfiguration('slam_params_file')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    yaw = LaunchConfiguration('yaw')
    map_width = LaunchConfiguration('map_width')
    map_height = LaunchConfiguration('map_height')
    map_origin_x = LaunchConfiguration('map_origin_x')
    map_origin_y = LaunchConfiguration('map_origin_y')
    safety_distance = LaunchConfiguration('safety_distance')
    slow_distance = LaunchConfiguration('slow_distance')

    # TurtleBot 4 Lite / Standard 仿真（只保留 TB4）
    sim_tb4 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(tb4_sim_launch),
        launch_arguments={
            'tb4_model': tb4_model,
            'world': world,
            'lidar_source': lidar_source,
            'max_bounce': max_bounce,
            'mirror_reflectivity': mirror_reflectivity,
            'real_time_factor': real_time_factor,
            'headless': headless,
            'gui_follow': gui_follow,
            'rviz': rviz,
            'software_rendering': software_rendering,
            'gpu_adapter': gpu_adapter,
            'x_pose': x_pose,
            'y_pose': y_pose,
            'yaw': yaw,
        }.items(),
    )

    # 没有指定 name，launch_ros 会把参数写到 "/**"，对进程内所有节点生效
    # （main_node 里同时创建 mapping_node 和 sensor_node）
    # 注意：不要给这个 Node 指定 name，否则 --ros-args -r __node:=... 会把
    # 进程内所有节点（mapping_node / sensor_node）都改成同一个名字。
    robot_node = Node(
        package='my_robot_project',
        executable='main_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'mapping_backend': ParameterValue(mapping_backend, value_type=str),
            # TB4 更重、低速下激光有效帧率低，统一用 0.15 / 0.5；
            # 之前 slam_toolbox 用过 0.10 / 0.35，但探索太慢。
            'max_linear_speed': 0.15,
            'max_angular_speed': 0.50,
            # 前方安全距离 / 减速区；窄环境可以适当放宽安全距离
            'safety_distance': ParameterValue(
                safety_distance, value_type=float),
            'slow_distance': ParameterValue(
                slow_distance, value_type=float),
            # odom_grid 地图范围；默认 400x400 @0.05 = 20x20 m。
            # 大场景（例如 slammap 环境）要调大，否则地图会被裁掉。
            'width': ParameterValue(map_width, value_type=int),
            'height': ParameterValue(map_height, value_type=int),
            'origin_x': ParameterValue(map_origin_x, value_type=float),
            'origin_y': ParameterValue(map_origin_y, value_type=float),
        }],
    )

    # 可选：外部 slam_toolbox 节点（mapping_backend:=slam_toolbox 时启动）。
    # 必须等第一帧 /scan 真正到达后再启动；与仿真同时启动时 slam_toolbox
    # 会一直停在 0x0 地图（实测问题）。wait_for_scan 收到一帧后退出，
    # 再用 OnProcessExit 触发 slam_toolbox。
    wait_scan = ExecuteProcess(
        cmd=['timeout', '60', 'python3',
             os.path.join(bringup_dir, 'scripts', 'wait_for_scan.py')],
        output='screen',
        condition=IfCondition(PythonExpression(
            ["'", mapping_backend, "' == 'slam_toolbox'"])),
    )

    slam_toolbox_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file,
            # 关闭官方 launch 的一次性生命周期激活；高负载下它可能因服务
            # 响应超时失败。下面用带重试的脚本完成 configure/activate。
            'autostart': 'false',
        }.items(),
    )

    activate_slam = ExecuteProcess(
        cmd=['bash',
             os.path.join(bringup_dir, 'scripts', 'activate_node.sh'),
             '/slam_toolbox'],
        output='screen',
    )

    slam_toolbox_launch = RegisterEventHandler(
        OnProcessExit(
            target_action=wait_scan,
            on_exit=[
                TimerAction(period=5.0, actions=[
                    slam_toolbox_include,
                    TimerAction(period=3.0, actions=[activate_slam]),
                ]),
            ],
        ),
    )

    # 可选：前沿自动探索，通过 /goal_pose 驱动已有的 NavigationModule
    explorer_node = Node(
        package='navigation_lib',
        executable='frontier_explorer',
        name='frontier_explorer',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # 低速探索时 8 s 内很容易走不了 15 cm，导致目标被误拉黑
            'progress_timeout': 15.0,
        }],
        condition=IfCondition(explore),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用 Gazebo 仿真时钟'),
        DeclareLaunchArgument(
            'tb4_model', default_value='lite',
            choices=['lite', 'standard'],
            description='TurtleBot4 型号：lite / standard'),
        DeclareLaunchArgument(
            'lidar_source', default_value='raycast',
            choices=['raycast', 'native'],
            description='raycast=CPU 静态 world 射线投射'
                        '（支持 <mirror> 镜面反射）；'
                        'native=gz 原生 gpu_lidar（动态障碍）'),
        DeclareLaunchArgument(
            'max_bounce', default_value='1',
            description='镜面最多连续反射次数；0 关闭反射'),
        DeclareLaunchArgument(
            'mirror_reflectivity', default_value='-1.0',
            description='覆盖所有镜子的反射率（0~1）；-1 使用 SDF 配置'),
        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(bringup_dir, 'worlds', 'room_world.world'),
            description='Gazebo world 文件的绝对路径'),
        DeclareLaunchArgument(
            'real_time_factor', default_value='2.0',
            description='仿真速度倍率（1.0 为实时）。本机实测 2.0 可稳定跑到 '
                        '约 1.8-2.0 RTF，CPU 仍有余量'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'gui_follow', default_value='true',
            description='true 时 Gazebo GUI 相机自动 Follow turtlebot4'
                        '（仅非 headless 生效）'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument(
            'software_rendering', default_value='false',
            description='true 时强制 Mesa 软件渲染（llvmpipe）；'
                        '默认走 WSL d3d12 硬件渲染'),
        DeclareLaunchArgument(
            'gpu_adapter', default_value='NVIDIA',
            description='WSL d3d12 使用的显卡名（MESA_D3D12_DEFAULT_ADAPTER_NAME），'
                        '如 NVIDIA / AMD；留空由 Mesa 选默认'),
        DeclareLaunchArgument(
            'explore', default_value='false',
            description='true 时启动 frontier_explorer 自动探索（不要同时遥控）'),
        DeclareLaunchArgument(
            'mapping_backend', default_value='odom_grid',
            description='建图后端：odom_grid / slam_toolbox / custom_slam'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'slam_toolbox.yaml'),
            description='slam_toolbox 参数文件'),
        DeclareLaunchArgument('x_pose', default_value='-3.5'),
        DeclareLaunchArgument('y_pose', default_value='2.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'map_width', default_value='400',
            description='odom_grid 地图宽度（格），0.05 m/格'),
        DeclareLaunchArgument(
            'map_height', default_value='400',
            description='odom_grid 地图高度（格）'),
        DeclareLaunchArgument(
            'map_origin_x', default_value='-10.0',
            description='odom_grid 地图左下角 x（map 系）'),
        DeclareLaunchArgument(
            'map_origin_y', default_value='-10.0',
            description='odom_grid 地图左下角 y（map 系）'),
        DeclareLaunchArgument(
            'safety_distance', default_value='0.40',
            description='激光前向安全距离（m）；窄环境可降到 0.30'),
        DeclareLaunchArgument(
            'slow_distance', default_value='0.60',
            description='前方减速距离（m）'),
        sim_tb4,
        wait_scan,
        slam_toolbox_launch,
        robot_node,
        explorer_node,
    ])
