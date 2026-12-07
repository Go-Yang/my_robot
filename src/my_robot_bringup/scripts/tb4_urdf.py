#!/usr/bin/env python3
"""生成 TurtleBot 4 的 URDF，并针对本项目的建图/导航做裁剪。

官方 irobot_create_description 在 gazebo:=ignition 下的仿真模型有几处会
让本项目的 odom_grid 建图失效或在这台无 3D 加速的开发机上表现异常：

1. 所有 gpu_lidar（RPLIDAR + 悬崖 + 红外）都去掉。激光改由
   `world_lidar.py` 用 world 几何 + Gazebo 真值位姿做 CPU 2D 射线投射，
   不再依赖 gz 的 Ogre 渲染（llvmpipe 下 gpu_lidar 会长时间只输出 inf）。
2. 模型自带一个 Sensors 系统插件（render_engine=ogre），和 world 里的
   Sensors 系统（ogre2）重复；一并去掉，只保留 world 的。
3. OAK-D 相机（rgbd_camera）保留，由 world 的 Sensors 系统渲染，并通过
   sim_turtlebot4.launch.py 里的 oakd_camera_bridge 桥接到 ROS。
4. RPLIDAR link 保留给 RViz/TF；合成扫描按 URDF 的激光安装外参生成
   （frame=rplidar_link），720 点、10 Hz，由 world_lidar.py 发布。

裁剪后只影响仿真外观/仿真传感器，不改变底盘运动学和 RPLIDAR 的
LaserScan 接口。

用法（供 robot_state_publisher 的 Command 调用）：
    tb4_urdf.py xacro <urdf.xacro> gazebo:=ignition
"""

import subprocess
import sys
import xml.etree.ElementTree as ET

# 只去掉 gpu_lidar：激光改由 world_lidar.py 用 CPU 射线投射生成。
# OAK-D 的 rgbd_camera 保留，由 world 的 Sensors 系统渲染。
KEEP_LIDARS = set()


def main() -> int:
    args = sys.argv[1:]
    keep_native_rplidar = False
    if args and args[0] == '--native-lidar':
        keep_native_rplidar = True
        args = args[1:]

    if not args:
        print('usage: tb4_urdf.py [--native-lidar] <command> [args...]',
              file=sys.stderr)
        return 2

    result = subprocess.run(args, capture_output=True, text=True)
    if result.returncode != 0:
        sys.stderr.write(result.stderr)
        return result.returncode

    root = ET.fromstring(result.stdout)

    keep_lidars = set(KEEP_LIDARS)
    if keep_native_rplidar:
        keep_lidars.add('rplidar')

    removed = 0
    for parent in root.iter():
        for child in list(parent):
            if (child.tag == 'sensor'
                    and child.get('type') == 'gpu_lidar'
                    and child.get('name') not in keep_lidars):
                parent.remove(child)
                removed += 1

    # 动态环境用原生 gpu_lidar；官方 RPLIDAR 是 62 Hz，降到 10 Hz
    # 以降低渲染负载，采样数和量程保持官方值（640 点 / 12 m）。
    if keep_native_rplidar:
        for sensor in root.iter('sensor'):
            if (sensor.get('type') == 'gpu_lidar'
                    and sensor.get('name') == 'rplidar'):
                for child in sensor:
                    if child.tag == 'update_rate':
                        child.text = '10.0'

    # create3 的 URDF 自带一个模型级 Sensors 系统插件（render_engine=ogre），
    # 而 world 里已经有 Sensors 系统（ogre2）。两个系统会对同一个雷达各发布
    # 一路数据：ogre2 那路正常，ogre 那路全是 range_min/inf，两路交错到达
    # /scan，建图就废了。去掉模型级的 Sensors 插件，只保留 world 的。
    for parent in root.iter():
        for child in list(parent):
            if (child.tag == 'plugin'
                    and (child.get('name') == 'gz::sim::systems::Sensors'
                         or 'sensors-system' in child.get('filename', ''))):
                parent.remove(child)

    # 注意：成功时不要往 stderr 写任何东西，launch 的 Command 会把
    # stderr 非空当成失败。
    _ = removed
    sys.stdout.write(ET.tostring(root, encoding='unicode'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
