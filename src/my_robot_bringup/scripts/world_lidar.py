#!/usr/bin/env python3
"""用 world 几何 + Gazebo 真值位姿生成 2D LaserScan（TB4 仿真专用）。

这台开发机没有 3D 加速，gz 的 gpu_lidar 走 Mesa llvmpipe 时会长时间只输出
inf（实测连续 100 s 没有一帧有效数据），靠它无法建图/导航。这个节点改成
CPU 2D 射线投射：

  - 启动时解析 world SDF 里的静态 box / plane 碰撞体
  - 订阅 /sim_ground_truth_pose（nav_msgs/Odometry，Gazebo 真值位姿）
  - 订阅 /robot_description，解析 base_frame -> frame_id 的关节链，得到
    激光安装位姿 (x, y, z, yaw)，因此模型里 RPLIDAR 的 rpy 可以是任意值
  - 10 Hz 发布 720 点 LaserScan 到 /scan

扫描数据发布在激光坐标系（frame_id，默认 rplidar_link）：
  世界射线角 = 底盘 yaw + 激光安装 yaw + 扫描角
  射线起点   = 底盘位置 + R(底盘 yaw) * (激光 x, y)
TF 消费者（slam_toolbox / RViz）会用同一安装外参把数据变换回底盘系，
所以模型保留官方 rpy=π/2 或改成 0 都能正确建图。

镜子模型：
  在 collision 里加自定义 <mirror> 标记（gz 会忽略未知标签，不影响加载）：

    <collision name="mirror_1">
      <geometry>
        <box><size>0.04 2.0 1.2</size></box>
      </geometry>
      <mirror>
        <enabled>true</enabled>
        <reflectivity>0.9</reflectivity>
        <double_sided>true</double_sided>
      </mirror>
    </collision>

  也支持 <plane>（<normal>/<size>，pose 的 roll/pitch 可任意倾斜）：

    <geometry>
      <plane><normal>0 0 1</normal><size>2.0 1.2</size></plane>
    </geometry>

  - box 会返回命中面的法线，因此用薄 box 做镜子最方便：gz 的物理/渲染
    也认识它；plane 则天然带法线，但 gz 物理把 plane 当无限平面。
  - gz 启动时会打印 “Element[mirror] ... not defined in SDF” 的警告，
    它只是提示未知标签，标签会被原样保留，不影响加载。
  - 射线命中镜面后按反射定律继续投射：
      反射后有回波 -> 返回总光程（SLAM 里的“镜子幽灵点”）
      反射后没回波 -> inf（光束被反射到别处，雷达收不到）
    reflectivity 是发生镜面反射的概率，其余概率按普通漫反射表面返回
    镜面本身的距离。
  - double_sided 默认 true（两面都反射）；设为 false 时只有正面反射：
    box 的正面是局部 +x 面，plane 的正面是 <normal> 方向。从背面打到
    镜子时按普通不透明表面返回镜面距离，不再弹射。
  - plane 的 size.x 沿面内水平轴、size.y 沿另一个面内轴（竖直镜面时
    就是高度）；不写 size 表示无限大平面。

参数：
    world_file        world SDF 绝对路径
    pose_topic        默认 /sim_ground_truth_pose
    scan_topic        默认 /scan
    frame_id          默认 rplidar_link（扫描数据所在坐标系）
    base_frame        默认 base_link（真值位姿所在坐标系）
    rate              默认 10.0 Hz
    num_rays          默认 720（0.5° 角分辨率，比真实 A1M8 的 1° 更密，
                      用于减少远处墙体采样空隙）
    range_min/max     默认 0.164 / 12.0 m
    lidar_height      默认 0.1395 m，解析到安装外参前作为扫描高度回退值
    max_bounce        默认 1，镜面最多连续反射次数；0 = 关闭反射
    mirror_reflectivity  默认 -1，>= 0 时覆盖 SDF 里所有镜子的反射率
"""

import math
import random
import re
import xml.etree.ElementTree as ET

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# 反射光线起点沿反射方向挪一点，避免下一次求交又和同一个面相交。
_SURFACE_EPS = 1e-4

_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _local(tag: str) -> str:
    return tag.split('}')[-1]


def _child(elem, name: str):
    """按本地名找直接子元素（兼容带 XML namespace 的 SDF）。"""
    if elem is None:
        return None
    for child in elem:
        if _local(child.tag) == name:
            return child
    return None


def _find(elem, path: str):
    node = elem
    for part in path.split('/'):
        node = _child(node, part)
        if node is None:
            return None
    return node


def _parse_pose(text: str):
    values = [float(v) for v in (text or '0 0 0 0 0 0').split()]
    while len(values) < 6:
        values.append(0.0)
    return values[:6]


def _parse_vec3(text: str):
    values = [float(v) for v in (text or '0 0 0').split()]
    while len(values) < 3:
        values.append(0.0)
    return values[:3]


def _rpy_matrix(roll: float, pitch: float, yaw: float):
    """URDF/SDF 固定轴 rpy -> 旋转矩阵（Rz(yaw) * Ry(pitch) * Rx(roll)）。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def _mat_mul(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3))


def _mat_vec(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _normalize(v):
    norm = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if norm < 1e-12:
        return None
    return (v[0] / norm, v[1] / norm, v[2] / norm)


def _compose_pose(parent_pos, parent_rot, pose6):
    """SDF 逐级 pose 复合：返回 child 在 world 系的 (position, rotation)。"""
    x, y, z, roll, pitch, yaw = pose6
    rot = _rpy_matrix(roll, pitch, yaw)
    offset = _mat_vec(parent_rot, (x, y, z))
    pos = (parent_pos[0] + offset[0],
           parent_pos[1] + offset[1],
           parent_pos[2] + offset[2])
    return pos, _mat_mul(parent_rot, rot)


def _urdf_chain_pose(urdf_text: str, base_frame: str, leaf_frame: str):
    """从 URDF 关节链求 base_frame -> leaf_frame 的位姿 (x, y, z, yaw)。

    找不到链路或 XML 解析失败时返回 None。
    """
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return None

    joints = {}
    for joint in root.iter('joint'):
        child = joint.find('child')
        parent = joint.find('parent')
        if child is None or parent is None:
            continue
        origin = joint.find('origin')
        xyz = _parse_vec3(origin.get('xyz') if origin is not None else None)
        rpy = _parse_vec3(origin.get('rpy') if origin is not None else None)
        joints[child.get('link')] = (parent.get('link'), xyz, rpy)

    chain = []
    link = leaf_frame
    while link != base_frame:
        if link not in joints:
            return None
        parent, xyz, rpy = joints[link]
        chain.append((xyz, rpy))
        link = parent

    rotation = _IDENTITY
    position = [0.0, 0.0, 0.0]
    for xyz, rpy in reversed(chain):
        offset = _mat_vec(rotation, xyz)
        position = [position[i] + offset[i] for i in range(3)]
        rotation = _mat_mul(rotation, _rpy_matrix(*rpy))

    yaw = math.atan2(rotation[1][0], rotation[0][0])
    return (position[0], position[1], position[2], yaw)


def _mirror_props(collision):
    """返回 (is_mirror, reflectivity, double_sided)。

    支持 <mirror><enabled>true</enabled><reflectivity>0.9</reflectivity>
    <double_sided>false</double_sided></mirror>；也兼容 collision 名字里
    带 mirror 但没写标签的情况。
    """
    mirror = _child(collision, 'mirror')
    if mirror is None:
        name = (collision.get('name') or '').lower()
        return ('mirror' in name, 1.0, True)

    enabled = _child(mirror, 'enabled')
    if enabled is not None and enabled.text is not None:
        if enabled.text.strip().lower() in ('0', 'false', 'no', 'off'):
            return (False, 1.0, True)

    reflectivity = 1.0
    refl = _child(mirror, 'reflectivity')
    if refl is not None and refl.text is not None:
        try:
            reflectivity = min(1.0, max(0.0, float(refl.text)))
        except ValueError:
            reflectivity = 1.0

    double_sided = True
    ds = _child(mirror, 'double_sided')
    if ds is not None and ds.text is not None:
        double_sided = (
            ds.text.strip().lower() not in ('0', 'false', 'no', 'off'))
    return (True, reflectivity, double_sided)


class _Box:
    """带任意 3D 旋转的 box（世界系中心 c、半尺寸 h、旋转 rot）。"""

    __slots__ = ('c', 'h', 'rot', 'is_mirror', 'reflectivity',
                 'double_sided', 'front')

    def __init__(self, c, h, rot, is_mirror=False, reflectivity=1.0,
                 double_sided=True):
        self.c = c
        self.h = h
        self.rot = rot
        self.is_mirror = is_mirror
        self.reflectivity = reflectivity
        self.double_sided = double_sided
        # 单面镜的正面 = box 局部 +x 面（rot 的第一列）
        self.front = (rot[0][0], rot[1][0], rot[2][0])

    def xy_bounds(self):
        r = self.rot
        ex = (abs(r[0][0]) * self.h[0] + abs(r[0][1]) * self.h[1]
              + abs(r[0][2]) * self.h[2])
        ey = (abs(r[1][0]) * self.h[0] + abs(r[1][1]) * self.h[1]
              + abs(r[1][2]) * self.h[2])
        return (self.c[0] - ex, self.c[1] - ey,
                self.c[0] + ex, self.c[1] + ey)


class _Plane:
    """有限矩形平面：世界系中心 c、单位法线 n、面内正交轴 u/v、半尺寸。"""

    __slots__ = ('c', 'n', 'u', 'v', 'half', 'is_mirror', 'reflectivity',
                 'double_sided', 'front')

    def __init__(self, c, n, u, v, half, is_mirror=False, reflectivity=1.0,
                 double_sided=True):
        self.c = c
        self.n = n
        self.u = u
        self.v = v
        self.half = half
        self.is_mirror = is_mirror
        self.reflectivity = reflectivity
        self.double_sided = double_sided
        # 单面镜的正面 = SDF <normal> 方向
        self.front = n

    def xy_bounds(self):
        if math.isinf(self.half[0]) or math.isinf(self.half[1]):
            return None
        ex = abs(self.u[0]) * self.half[0] + abs(self.v[0]) * self.half[1]
        ey = abs(self.u[1]) * self.half[0] + abs(self.v[1]) * self.half[1]
        return (self.c[0] - ex, self.c[1] - ey,
                self.c[0] + ex, self.c[1] + ey)


def _plane_axes(normal):
    """给平面法线挑一组面内正交轴。

    u 取 world x 在平面上的投影，退化时用 world y；v = n × u。
    竖直镜面（法线水平）时 u 水平、v 竖直，size.x 是宽度、size.y 是高度。
    """
    n = normal
    u = _normalize((1.0 - n[0] * n[0], -n[0] * n[1], -n[0] * n[2]))
    if u is None:
        u = _normalize((-n[1] * n[0], 1.0 - n[1] * n[1], -n[1] * n[2]))
    if u is None:
        u = (1.0, 0.0, 0.0)
    return u, _cross(n, u)


def _iter_primitives(world_file):
    """解析 world 静态碰撞体，返回 _Box / _Plane 列表（世界坐标系）。"""
    text = open(world_file, 'r', errors='replace').read()
    # 这个 world 的注释里画了 ASCII 图，包含 "--"，XML 解析器会报错；
    # 先去掉注释再解析。
    text = re.sub(r'<!--.*?-->', '', text, flags=re.S)
    root = ET.fromstring(text)

    world = None
    for elem in root.iter():
        if _local(elem.tag) == 'world':
            world = elem
            break
    if world is None:
        return []

    primitives = []
    for model in world:
        if _local(model.tag) != 'model':
            continue
        mpose_el = _child(model, 'pose')
        mpos, mrot = _compose_pose(
            (0.0, 0.0, 0.0), _IDENTITY,
            _parse_pose(mpose_el.text if mpose_el is not None else None))
        for link in model:
            if _local(link.tag) != 'link':
                continue
            lpose_el = _child(link, 'pose')
            lpos, lrot = _compose_pose(
                mpos, mrot,
                _parse_pose(lpose_el.text if lpose_el is not None else None))
            for collision in link:
                if _local(collision.tag) != 'collision':
                    continue
                cpose_el = _child(collision, 'pose')
                cpos, crot = _compose_pose(
                    lpos, lrot,
                    _parse_pose(cpose_el.text if cpose_el is not None
                                else None))
                geometry = _child(collision, 'geometry')
                if geometry is None:
                    continue
                is_mirror, reflectivity, double_sided = _mirror_props(
                    collision)

                box_size = _find(geometry, 'box/size')
                if box_size is not None and box_size.text:
                    vals = [float(v) for v in box_size.text.split()]
                    while len(vals) < 3:
                        vals.append(0.0)
                    primitives.append(_Box(
                        cpos,
                        (vals[0] / 2.0, vals[1] / 2.0, vals[2] / 2.0),
                        crot, is_mirror, reflectivity, double_sided))
                    continue

                plane = _child(geometry, 'plane')
                if plane is not None:
                    normal_el = _child(plane, 'normal')
                    if normal_el is not None and normal_el.text:
                        n_local = _normalize(_parse_vec3(normal_el.text))
                    else:
                        n_local = (0.0, 0.0, 1.0)
                    if n_local is None:
                        n_local = (0.0, 0.0, 1.0)
                    n_world = _normalize(_mat_vec(crot, n_local))
                    if n_world is None:
                        continue
                    u, v = _plane_axes(n_world)
                    size_el = _child(plane, 'size')
                    if size_el is not None and size_el.text:
                        vals = [float(x) for x in size_el.text.split()]
                        while len(vals) < 2:
                            vals.append(0.0)
                        half = (vals[0] / 2.0, vals[1] / 2.0)
                    else:
                        half = (math.inf, math.inf)
                    primitives.append(_Plane(
                        cpos, n_world, u, v, half,
                        is_mirror, reflectivity, double_sided))
    return primitives


def _ray_box(ox, oy, oz, dx, dy, dz, box):
    """射线与带旋转 box 求交，返回 (t, 命中面法线) 或 None。"""
    r = box.rot
    wx, wy, wz = ox - box.c[0], oy - box.c[1], oz - box.c[2]
    # world -> box 局部系（R^T v；R 的每一行是一个局部轴在世界系的方向）
    lx = r[0][0] * wx + r[1][0] * wy + r[2][0] * wz
    ly = r[0][1] * wx + r[1][1] * wy + r[2][1] * wz
    lz = r[0][2] * wx + r[1][2] * wy + r[2][2] * wz
    ldx = r[0][0] * dx + r[1][0] * dy + r[2][0] * dz
    ldy = r[0][1] * dx + r[1][1] * dy + r[2][1] * dz
    ldz = r[0][2] * dx + r[1][2] * dy + r[2][2] * dz

    tmin, tmax = -math.inf, math.inf
    near_axis = 0
    near_sign = 0.0
    far_axis = 0
    far_sign = 0.0
    for axis, (origin, direction, extent) in enumerate((
            (lx, ldx, box.h[0]),
            (ly, ldy, box.h[1]),
            (lz, ldz, box.h[2]))):
        if abs(direction) < 1e-12:
            if origin < -extent or origin > extent:
                return None
            continue
        t1 = (-extent - origin) / direction
        t2 = (extent - origin) / direction
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > tmin:
            tmin = t1
            near_axis = axis
            near_sign = -1.0 if direction > 0.0 else 1.0
        if t2 < tmax:
            tmax = t2
            far_axis = axis
            far_sign = 1.0 if direction > 0.0 else -1.0
        if tmin > tmax:
            return None
    if tmax < 0.0:
        return None
    if tmin > 0.0:
        t = tmin
        axis, sign = near_axis, near_sign
    else:
        # 起点在 box 内部：从出口面出去
        t = tmax
        axis, sign = far_axis, far_sign
    if t <= 0.0:
        return None

    # R 的第 axis 列 = 局部轴 axis 在世界系的方向
    nx = r[0][axis] * sign
    ny = r[1][axis] * sign
    nz = r[2][axis] * sign
    if dx * nx + dy * ny + dz * nz > 0.0:
        nx, ny, nz = -nx, -ny, -nz
    return t, (nx, ny, nz)


def _ray_plane(ox, oy, oz, dx, dy, dz, plane):
    """射线与有限矩形平面求交，返回 (t, 朝向射线的法线) 或 None。"""
    n = plane.n
    denom = n[0] * dx + n[1] * dy + n[2] * dz
    if abs(denom) < 1e-12:
        return None
    t = (n[0] * (plane.c[0] - ox)
         + n[1] * (plane.c[1] - oy)
         + n[2] * (plane.c[2] - oz)) / denom
    if t <= 0.0:
        return None
    if not (math.isinf(plane.half[0]) or math.isinf(plane.half[1])):
        hx = ox + t * dx - plane.c[0]
        hy = oy + t * dy - plane.c[1]
        hz = oz + t * dz - plane.c[2]
        pu = hx * plane.u[0] + hy * plane.u[1] + hz * plane.u[2]
        pv = hx * plane.v[0] + hy * plane.v[1] + hz * plane.v[2]
        if abs(pu) > plane.half[0] or abs(pv) > plane.half[1]:
            return None
    if denom > 0.0:
        return t, (-n[0], -n[1], -n[2])
    return t, n


def _ray_primitive(ox, oy, oz, dx, dy, dz, prim):
    if isinstance(prim, _Box):
        return _ray_box(ox, oy, oz, dx, dy, dz, prim)
    return _ray_plane(ox, oy, oz, dx, dy, dz, prim)


def _build_grid(primitives, cell_size):
    """把 primitives 按世界 XY 包围盒登记到均匀网格。

    返回 (grid, unbounded)：unbounded 是无限平面索引，不登记网格，
    每段射线都要单独求交。
    """
    grid = {}
    unbounded = []
    for index, prim in enumerate(primitives):
        bounds = prim.xy_bounds()
        if bounds is None:
            unbounded.append(index)
            continue
        ix0 = math.floor(bounds[0] / cell_size)
        ix1 = math.floor(bounds[2] / cell_size)
        iy0 = math.floor(bounds[1] / cell_size)
        iy1 = math.floor(bounds[3] / cell_size)
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                grid.setdefault((ix, iy), []).append(index)
    return grid, unbounded


class WorldLidar(Node):
    def __init__(self) -> None:
        super().__init__('world_lidar')
        world_file = self.declare_parameter('world_file', '').value
        pose_topic = self.declare_parameter(
            'pose_topic', '/sim_ground_truth_pose').value
        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.frame_id = self.declare_parameter(
            'frame_id', 'rplidar_link').value
        self.base_frame = self.declare_parameter(
            'base_frame', 'base_link').value
        self.rate = float(self.declare_parameter('rate', 10.0).value)
        self.num_rays = int(self.declare_parameter('num_rays', 720).value)
        self.range_min = float(self.declare_parameter(
            'range_min', 0.164).value)
        self.range_max = float(self.declare_parameter(
            'range_max', 12.0).value)
        self.lidar_height = float(self.declare_parameter(
            'lidar_height', 0.1395).value)
        self.max_bounce = max(0, int(self.declare_parameter(
            'max_bounce', 1).value))
        self.mirror_reflectivity = float(self.declare_parameter(
            'mirror_reflectivity', -1.0).value)
        self.robot_description_topic = self.declare_parameter(
            'robot_description_topic', 'robot_description').value

        if not world_file:
            raise RuntimeError('world_lidar: 必须提供 world_file 参数')

        self.primitives = _iter_primitives(world_file)
        if self.mirror_reflectivity >= 0.0:
            value = min(1.0, max(0.0, self.mirror_reflectivity))
            for prim in self.primitives:
                if prim.is_mirror:
                    prim.reflectivity = value
        mirror_count = sum(
            1 for prim in self.primitives if prim.is_mirror)

        self.grid_cell = float(self.declare_parameter(
            'grid_cell', 0.5).value)
        self.grid, self.unbounded = _build_grid(
            self.primitives, self.grid_cell)

        self.pose = None
        self.last_pose_stamp = None

        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(LaserScan, scan_topic, qos)
        # 真值位姿由 gz 桥接/pose_republisher 发布，通常是 BEST_EFFORT；
        # 订阅端也用 BEST_EFFORT 才能兼容两种 QoS。
        pose_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.sub = self.create_subscription(
            Odometry, pose_topic, self.pose_callback, pose_qos)

        # 激光相对 base_frame 的安装位姿，从 /robot_description 的关节链解析。
        # 解析完成前不发布 /scan，避免用错的外参建图。
        self.lidar_x = 0.0
        self.lidar_y = 0.0
        self.lidar_z = self.lidar_height
        self.lidar_yaw = 0.0
        self.extrinsics_ready = self.frame_id == self.base_frame
        self._waiting_logged = False
        if not self.extrinsics_ready:
            desc_qos = QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
            self.description_sub = self.create_subscription(
                String, self.robot_description_topic,
                self.description_callback, desc_qos)

        self.timer = self.create_timer(
            1.0 / max(self.rate, 1.0), self.publish_scan)
        self.get_logger().info(
            f'world_lidar: world={world_file}, '
            f'primitives={len(self.primitives)} (mirrors={mirror_count}), '
            f'max_bounce={self.max_bounce}, '
            f'grid_cells={len(self.grid)} (cell={self.grid_cell} m), '
            f'rays={self.num_rays}, rate={self.rate} Hz, '
            f'scan_topic={scan_topic}, frame={self.frame_id}, '
            f'base={self.base_frame}, '
            f'extrinsics={"identity" if self.extrinsics_ready else "waiting"}')

    def _cast_segment(self, ox, oy, oz, dx, dy, dz, max_range):
        """单段直线求交，返回 (t, nx, ny, nz, is_mirror, reflectivity, prim)。

        只返回最近的命中；没有命中返回 None。
        """
        nearest = max_range
        hit = None

        # 无限平面不登记网格，每段都要测（典型：没写 size 的地面）。
        for index in self.unbounded:
            result = _ray_primitive(
                ox, oy, oz, dx, dy, dz, self.primitives[index])
            if result is None:
                continue
            t, normal = result
            if 0.0 < t < nearest:
                nearest = t
                prim = self.primitives[index]
                hit = (t, normal[0], normal[1], normal[2],
                       prim.is_mirror, prim.reflectivity, prim)

        # 网格 DDA：只测射线经过格子内的碰撞体。
        cell = self.grid_cell
        ix = math.floor(ox / cell)
        iy = math.floor(oy / cell)
        if dx > 0.0:
            step_x = 1
            t_max_x = ((ix + 1) * cell - ox) / dx
            t_delta_x = cell / dx
        elif dx < 0.0:
            step_x = -1
            t_max_x = (ix * cell - ox) / dx
            t_delta_x = -cell / dx
        else:
            step_x = 0
            t_max_x = math.inf
            t_delta_x = math.inf
        if dy > 0.0:
            step_y = 1
            t_max_y = ((iy + 1) * cell - oy) / dy
            t_delta_y = cell / dy
        elif dy < 0.0:
            step_y = -1
            t_max_y = (iy * cell - oy) / dy
            t_delta_y = -cell / dy
        else:
            step_y = 0
            t_max_y = math.inf
            t_delta_y = math.inf

        t_entry = 0.0
        tested = set()
        while t_entry <= max_range and t_entry <= nearest:
            for index in self.grid.get((ix, iy), ()):
                if index in tested:
                    continue
                tested.add(index)
                result = _ray_primitive(
                    ox, oy, oz, dx, dy, dz, self.primitives[index])
                if result is None:
                    continue
                t, normal = result
                if 0.0 < t < nearest:
                    nearest = t
                    prim = self.primitives[index]
                    hit = (t, normal[0], normal[1], normal[2],
                           prim.is_mirror, prim.reflectivity, prim)
            if t_max_x < t_max_y:
                t_entry = t_max_x
                ix += step_x
                t_max_x += t_delta_x
            else:
                t_entry = t_max_y
                iy += step_y
                t_max_y += t_delta_y
            if step_x == 0 and step_y == 0:
                break
        return hit

    def _cast_ray(self, x, y, z, dx, dy, dz):
        """带镜面反射的射线投射，返回总光程；没有回波返回 inf。"""
        total = 0.0
        bounces = 0
        while True:
            remaining = self.range_max - total
            if remaining <= 0.0:
                return math.inf
            hit = self._cast_segment(x, y, z, dx, dy, dz, remaining)
            if hit is None:
                return math.inf
            t, nx, ny, nz, is_mirror, reflectivity, prim = hit
            total += t

            if not is_mirror or bounces >= self.max_bounce:
                return total
            if not prim.double_sided:
                # 单面镜：从背面打过来按普通不透明表面处理。
                front = prim.front
                if dx * front[0] + dy * front[1] + dz * front[2] > 0.0:
                    return total
            if reflectivity <= 0.0 or random.random() > reflectivity:
                # 这部分光按漫反射处理：返回镜面本身的回波。
                return total

            # 反射定律：r = d - 2(d·n)n
            hx = x + t * dx
            hy = y + t * dy
            hz = z + t * dz
            dot = dx * nx + dy * ny + dz * nz
            rdx = dx - 2.0 * dot * nx
            rdy = dy - 2.0 * dot * ny
            rdz = dz - 2.0 * dot * nz
            norm = math.sqrt(rdx * rdx + rdy * rdy + rdz * rdz)
            if norm < 1e-9:
                return total
            rdx, rdy, rdz = rdx / norm, rdy / norm, rdz / norm
            # 沿反射方向挪一点，避免下一次求交又打中同一个表面。
            x = hx + rdx * _SURFACE_EPS
            y = hy + rdy * _SURFACE_EPS
            z = hz + rdz * _SURFACE_EPS
            dx, dy, dz = rdx, rdy, rdz
            bounces += 1

    def pose_callback(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw, p.z)
        self.last_pose_stamp = msg.header.stamp

    def description_callback(self, msg: String) -> None:
        pose = _urdf_chain_pose(msg.data, self.base_frame, self.frame_id)
        if pose is None:
            self.get_logger().error(
                f'world_lidar: 无法在 robot_description 中找到 '
                f'{self.base_frame} -> {self.frame_id} 的关节链，暂停发布 /scan')
            return
        self.lidar_x, self.lidar_y, self.lidar_z, self.lidar_yaw = pose
        self.extrinsics_ready = True
        self.get_logger().info(
            f'world_lidar: 激光安装位姿 {self.base_frame} -> {self.frame_id}: '
            f'x={self.lidar_x:.4f} y={self.lidar_y:.4f} '
            f'z={self.lidar_z:.4f} '
            f'yaw={math.degrees(self.lidar_yaw):.2f} deg')

    def publish_scan(self) -> None:
        if self.pose is None:
            return
        if not self.extrinsics_ready:
            if not self._waiting_logged:
                self._waiting_logged = True
                self.get_logger().warn(
                    f'world_lidar: 等待 {self.robot_description_topic} 中的 '
                    f'{self.base_frame} -> {self.frame_id} 安装位姿，'
                    '暂停发布 /scan')
            return

        x, y, yaw, z = self.pose
        # 激光安装点随底盘位姿旋转到世界系
        lidar_x = x + math.cos(yaw) * self.lidar_x - math.sin(yaw) * self.lidar_y
        lidar_y = y + math.sin(yaw) * self.lidar_x + math.cos(yaw) * self.lidar_y
        lidar_z = z + self.lidar_z
        base_angle = yaw + self.lidar_yaw

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frame_id
        scan.angle_min = 0.0
        scan.angle_increment = 2.0 * math.pi / self.num_rays
        scan.angle_max = 2.0 * math.pi - scan.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / max(self.rate, 1.0)
        scan.range_min = self.range_min
        scan.range_max = self.range_max

        ranges = []
        for i in range(self.num_rays):
            # 数据角是激光系；换到世界系要加底盘 yaw 和安装 yaw
            world_angle = base_angle + i * scan.angle_increment
            dx, dy = math.cos(world_angle), math.sin(world_angle)
            nearest = self._cast_ray(lidar_x, lidar_y, lidar_z, dx, dy, 0.0)
            if nearest == math.inf:
                ranges.append(math.inf)
            else:
                ranges.append(
                    min(max(nearest, self.range_min), self.range_max))

        scan.ranges = ranges
        self.pub.publish(scan)


def main() -> None:
    rclpy.init()
    node = WorldLidar()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
