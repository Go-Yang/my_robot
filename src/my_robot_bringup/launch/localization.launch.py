#!/usr/bin/env python3
"""静态地图定位：nav2 map_server + AMCL。

适合“先建图保存，再加载地图导航”的流程。AMCL 会发布 map -> odom，
所以不要再同时跑静态 map->odom 或 slam_toolbox。

用法：
    ros2 launch my_robot_bringup localization.launch.py \
        map_file:=/home/younger/workspace/my_robot/maps/room_map_1126.yaml

    # 机器人不在建图起点：不要用默认 (0,0,0)，改为 RViz 里点 2D Pose Estimate
    ros2 launch my_robot_bringup localization.launch.py \
        map_file:=... set_initial_pose:=false

    # 或者直接给当前位姿
    ros2 launch my_robot_bringup localization.launch.py \
        map_file:=... initial_x:=1.2 initial_y:=-0.5 initial_yaw:=1.57

默认初始位姿 (0,0,0) 对应“仿真刚出生、还没动过”的默认情况。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _launch_setup(context, *args, **kwargs):
    bringup_dir = get_package_share_directory('my_robot_bringup')

    map_file = LaunchConfiguration('map_file').perform(context).strip()
    if not map_file:
        raise RuntimeError(
            '必须指定 map_file，例如 '
            'map_file:=$HOME/workspace/my_robot/maps/room_map_1126.yaml')
    if not os.path.isabs(map_file):
        map_file = os.path.abspath(map_file)
    if not os.path.isfile(map_file):
        raise RuntimeError(f'找不到地图 YAML：{map_file}')

    params_file = LaunchConfiguration('params_file').perform(context)
    if not os.path.isfile(params_file):
        raise RuntimeError(f'找不到 AMCL 参数文件：{params_file}')

    use_sim_time = _as_bool(
        LaunchConfiguration('use_sim_time').perform(context))
    autostart = _as_bool(LaunchConfiguration('autostart').perform(context))
    set_initial_pose = _as_bool(
        LaunchConfiguration('set_initial_pose').perform(context))
    try:
        initial_x = float(LaunchConfiguration('initial_x').perform(context))
        initial_y = float(LaunchConfiguration('initial_y').perform(context))
        initial_yaw = float(LaunchConfiguration('initial_yaw').perform(context))
    except ValueError as exc:
        raise RuntimeError(
            'initial_x / initial_y / initial_yaw 必须是数字') from exc

    activate_script = os.path.join(bringup_dir, 'scripts', 'activate_node.sh')

    print(f'[localization.launch] map={map_file}')
    print(f'[localization.launch] amcl_params={params_file}, '
          f'use_sim_time={use_sim_time}, autostart={autostart}')
    if set_initial_pose:
        print('[localization.launch] initial_pose='
              f'({initial_x}, {initial_y}, yaw={initial_yaw})')
    else:
        print('[localization.launch] 等待 RViz 2D Pose Estimate 设置初始位姿')

    actions = [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': map_file,
                'topic_name': 'map',
                'frame_id': 'map',
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'set_initial_pose': set_initial_pose,
                    'initial_pose.x': ParameterValue(
                        initial_x, value_type=float),
                    'initial_pose.y': ParameterValue(
                        initial_y, value_type=float),
                    'initial_pose.z': 0.0,
                    'initial_pose.yaw': ParameterValue(
                        initial_yaw, value_type=float),
                },
            ],
        ),
    ]

    # map_server 先激活并发布 /map；AMCL 晚几秒激活，确保能拿到图。
    # 用带重试的 activate_node.sh，避免高负载下 lifecycle 转换超时。
    if autostart:
        actions += [
            TimerAction(period=2.0, actions=[
                ExecuteProcess(
                    cmd=['bash', activate_script, '/map_server'],
                    output='screen'),
            ]),
            TimerAction(period=5.0, actions=[
                ExecuteProcess(
                    cmd=['bash', activate_script, '/amcl'],
                    output='screen'),
            ]),
        ]

    return actions


def generate_launch_description():
    bringup_dir = get_package_share_directory('my_robot_bringup')
    default_params = os.path.join(bringup_dir, 'config', 'amcl.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_file', default_value='',
            description='地图 YAML 绝对路径（或相对当前目录）；必填'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='AMCL 参数文件'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='使用 Gazebo 仿真时钟；真机设 false'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='自动 configure + activate map_server 和 amcl'),
        DeclareLaunchArgument(
            'set_initial_pose', default_value='true',
            description='true 时用 initial_x/y/yaw 直接初始化 AMCL；'
                        '不在出生点时设 false 并用 RViz 2D Pose Estimate'),
        DeclareLaunchArgument(
            'initial_x', default_value='0.0',
            description='AMCL 初始位姿 x（map 系）'),
        DeclareLaunchArgument(
            'initial_y', default_value='0.0',
            description='AMCL 初始位姿 y（map 系）'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='0.0',
            description='AMCL 初始位姿 yaw（rad，map 系）'),
        OpaqueFunction(function=_launch_setup),
    ])
