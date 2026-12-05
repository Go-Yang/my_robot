#!/usr/bin/env python3
"""从灰度占据栅格图生成 Gazebo world（box 墙）。

输入：
  - nav2 map_saver 生成的 PGM + YAML（推荐，自动读分辨率/原点/阈值）
  - 或者任意灰度图片 + --resolution/--origin-x/--origin-y

处理流程：
  1. 按 YAML 阈值提取占据格（墙）
  2. 去掉小连通域噪声、闭运算补 1 格墙缝
  3. 可选：沿占据区域外接矩形补一整圈外墙（--close-outer）
  4. 行游程合并成矩形，减少 box 数量
  5. 可选：墙最小厚度（--min-thickness）
  6. 输出 SDF world + 预览 PNG

坐标约定：
  world = map + (--spawn-x, --spawn-y)
  默认 spawn=(-3.5, 2.0)，即 map 原点 (0,0) 对应默认出生点，
  这样配合 room_map_1126.yaml 和 AMCL set_initial_pose=(0,0,0) 使用。

示例：
  python3 map_to_world.py maps/room_map_1126.yaml \
      -o src/my_robot_bringup/worlds/room_world_from_map.world \
      --close-outer --min-thickness 0.10 \
      --preview /tmp/room_world_from_map.png
"""

import argparse
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy import ndimage


def _load_map(path: str, args) -> dict:
    if path.lower().endswith(('.yaml', '.yml')):
        with open(path, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        yaml_dir = os.path.dirname(os.path.abspath(path))
        image_path = meta['image']
        if not os.path.isabs(image_path):
            image_path = os.path.join(yaml_dir, image_path)
        resolution = float(meta['resolution'])
        origin = (float(meta['origin'][0]), float(meta['origin'][1]))
        negate = int(meta.get('negate', 0))
        occupied_thresh = float(meta.get('occupied_thresh', 0.65))
        free_thresh = float(meta.get('free_thresh', 0.196))
    else:
        image_path = path
        resolution = args.resolution
        origin = (args.origin_x, args.origin_y)
        negate = args.negate
        occupied_thresh = args.occupied_thresh
        free_thresh = args.free_thresh

    if resolution <= 0.0:
        raise ValueError('resolution 必须大于 0')
    if not os.path.isfile(image_path):
        raise FileNotFoundError(f'找不到地图图片：{image_path}')

    image = np.array(Image.open(image_path).convert('L'), dtype=np.float32)
    return {
        'image': image,
        'image_path': image_path,
        'resolution': resolution,
        'origin': origin,
        'negate': negate,
        'occupied_thresh': occupied_thresh,
        'free_thresh': free_thresh,
    }


def _remove_small(mask: np.ndarray, min_cells: int) -> np.ndarray:
    if min_cells <= 1 or not mask.any():
        return mask
    labeled, count = ndimage.label(mask, structure=np.ones((3, 3), bool))
    if count == 0:
        return mask
    sizes = ndimage.sum(mask, labeled, range(1, count + 1))
    keep = np.zeros(count + 1, bool)
    keep[1:] = sizes >= min_cells
    return keep[labeled]


def _close_outer_boundary(mask: np.ndarray) -> np.ndarray:
    """沿占据区域的外接矩形补一圈 1 格墙，补掉地图边缘未观测的缺口。"""
    rows, cols = np.where(mask)
    if rows.size == 0:
        return mask
    r0, r1 = int(rows.min()), int(rows.max())
    c0, c1 = int(cols.min()), int(cols.max())
    out = mask.copy()
    out[r0, c0:c1 + 1] = True
    out[r1, c0:c1 + 1] = True
    out[r0:r1 + 1, c0] = True
    out[r0:r1 + 1, c1] = True
    return out


def _extract_rectangles(mask: np.ndarray) -> list:
    """把二值图分解成不重叠矩形（行游程 + 垂直合并）。"""
    active = {}
    rectangles = []
    height, width = mask.shape
    for row in range(height):
        runs = []
        col = 0
        while col < width:
            if mask[row, col]:
                start = col
                while col < width and mask[row, col]:
                    col += 1
                runs.append((start, col - 1))
            else:
                col += 1
        runs = set(runs)

        for run in list(active):
            if run not in runs:
                rectangles.append(
                    (run[0], run[1], active.pop(run), row - 1))
        for run in runs:
            if run not in active:
                active[run] = row

    for run, start_row in active.items():
        rectangles.append(
            (run[0], run[1], start_row, height - 1))
    return rectangles


def _rect_to_world(rect, info, spawn):
    c0, c1, r0, r1 = rect
    res = info['resolution']
    ox, oy = info['origin']
    height = info['image'].shape[0]
    spawn_x, spawn_y = spawn
    x_min = ox + c0 * res + spawn_x
    x_max = ox + (c1 + 1) * res + spawn_x
    y_min = oy + (height - 1 - r1) * res + spawn_y
    y_max = oy + (height - r0) * res + spawn_y
    return x_min, y_min, x_max, y_max


def _apply_min_thickness(boxes, min_thickness):
    if min_thickness <= 0.0:
        return boxes
    result = []
    for x_min, y_min, x_max, y_max in boxes:
        width = x_max - x_min
        depth = y_max - y_min
        cx = 0.5 * (x_min + x_max)
        cy = 0.5 * (y_min + y_max)
        if width < min_thickness:
            x_min, x_max = cx - min_thickness / 2, cx + min_thickness / 2
        if depth < min_thickness:
            y_min, y_max = cy - min_thickness / 2, cy + min_thickness / 2
        result.append((x_min, y_min, x_max, y_max))
    return result


def _merge_boxes(boxes, resolution):
    """合并共线、相接/重叠的矩形，去掉栅格化造成的重复墙段。"""
    changed = True
    while changed:
        changed = False
        merged = []
        used = [False] * len(boxes)
        for i, (x0, y0, x1, y1) in enumerate(boxes):
            if used[i]:
                continue
            width_i, depth_i = x1 - x0, y1 - y0
            for j in range(i + 1, len(boxes)):
                if used[j]:
                    continue
                a0, b0, a1, b1 = boxes[j]
                width_j, depth_j = a1 - a0, b1 - b0
                if width_i >= depth_i and width_j >= depth_j:
                    # 两段都是横向墙：y 带重叠或间隙不超过一格
                    if (depth_i <= 0.6 and depth_j <= 0.6
                            and min(y1, b1) - max(y0, b0)
                            >= -resolution * 1.01
                            and max(x0, a0) - min(x1, a1)
                            <= resolution * 1.01):
                        ux0, ux1 = min(x0, a0), max(x1, a1)
                        uy0, uy1 = min(y0, b0), max(y1, b1)
                        union_area = (ux1 - ux0) * (uy1 - uy0)
                        area_i = (x1 - x0) * (y1 - y0)
                        area_j = (a1 - a0) * (b1 - b0)
                        if (uy1 - uy0 <= 0.6
                                and union_area <= (area_i + area_j) * 1.25):
                            x0, x1 = ux0, ux1
                            y0, y1 = uy0, uy1
                            width_i, depth_i = x1 - x0, y1 - y0
                            used[j] = True
                            changed = True
                            continue
                elif depth_i > width_i and depth_j > width_j:
                    # 两段都是纵向墙：x 带重叠或间隙不超过一格
                    if (width_i <= 0.6 and width_j <= 0.6
                            and min(x1, a1) - max(x0, a0)
                            >= -resolution * 1.01
                            and max(y0, b0) - min(y1, b1)
                            <= resolution * 1.01):
                        ux0, ux1 = min(x0, a0), max(x1, a1)
                        uy0, uy1 = min(y0, b0), max(y1, b1)
                        union_area = (ux1 - ux0) * (uy1 - uy0)
                        area_i = (x1 - x0) * (y1 - y0)
                        area_j = (a1 - a0) * (b1 - b0)
                        if (ux1 - ux0 <= 0.6
                                and union_area <= (area_i + area_j) * 1.25):
                            x0, x1 = ux0, ux1
                            y0, y1 = uy0, uy1
                            width_i, depth_i = x1 - x0, y1 - y0
                            used[j] = True
                            changed = True
                            continue
            merged.append((x0, y0, x1, y1))
        boxes = merged
    return boxes


def _format_world(info, boxes, args, world_name):
    wall_height = args.wall_height
    lines = [
        '<?xml version="1.0" ?>',
        '<!--',
        f'  由 scripts/map_to_world.py 从 {os.path.basename(info["image_path"])} 生成。',
        f'  栅格：{info["image"].shape[1]} x {info["image"].shape[0]}',
        f'  分辨率：{info["resolution"]} m/cell',
        f'  原点：({info["origin"][0]}, {info["origin"][1]})',
        f'  map(0,0) 对应 world：({args.spawn_x}, {args.spawn_y})',
        f'  墙：{len(boxes)} 个 box，高 {wall_height} m',
        '  生成后可以在本文件上继续手工精修。',
        '-->',
        '<sdf version="1.8">',
        f'  <world name="{world_name}">',
        '',
        '    <scene>',
        '      <ambient>0.6 0.6 0.6 1</ambient>',
        '      <background>0.75 0.75 0.8 1</background>',
        '      <shadows>false</shadows>',
        '    </scene>',
        '',
        '    <physics name="default_physics" default="1" type="ode">',
        '      <max_step_size>0.001</max_step_size>',
        '      <real_time_factor>1.0</real_time_factor>',
        '      <real_time_update_rate>1000</real_time_update_rate>',
        '    </physics>',
        '',
        '    <plugin filename="gz-sim-physics-system" '
        'name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" '
        'name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" '
        'name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" '
        'name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <plugin filename="gz-sim-imu-system" '
        'name="gz::sim::systems::Imu"/>',
        '',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>0.9 0.9 0.9 1</diffuse>',
        '      <specular>0.2 0.2 0.2 1</specular>',
        '      <attenuation>',
        '        <range>1000</range>',
        '        <constant>0.9</constant>',
        '        <linear>0.01</linear>',
        '        <quadratic>0.001</quadratic>',
        '      </attenuation>',
        '      <direction>-0.5 0.1 -0.9</direction>',
        '    </light>',
        '',
        '    <!-- 地面 -->',
        '    <model name="ground_plane">',
        '      <static>true</static>',
        '      <link name="link">',
        '        <collision name="collision">',
        '          <geometry>',
        '            <plane><normal>0 0 1</normal><size>30 30</size></plane>',
        '          </geometry>',
        '          <surface>',
        '            <friction>',
        '              <ode><mu>100</mu><mu2>50</mu2></ode>',
        '            </friction>',
        '          </surface>',
        '        </collision>',
        '        <visual name="visual">',
        '          <geometry>',
        '            <plane><normal>0 0 1</normal><size>30 30</size></plane>',
        '          </geometry>',
        '          <material>',
        '            <ambient>0.8 0.8 0.8 1</ambient>',
        '            <diffuse>0.8 0.8 0.8 1</diffuse>',
        '          </material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '',
    ]

    for index, (x_min, y_min, x_max, y_max) in enumerate(boxes):
        width = x_max - x_min
        depth = y_max - y_min
        if width <= 0.0 or depth <= 0.0:
            continue
        cx = 0.5 * (x_min + x_max)
        cy = 0.5 * (y_min + y_max)
        lines += [
            f'    <!-- wall {index}: x[{x_min:.3f}, {x_max:.3f}] '
            f'y[{y_min:.3f}, {y_max:.3f}] -->',
            f'    <model name="wall_{index:04d}">',
            '      <static>true</static>',
            f'      <pose>{cx:.4f} {cy:.4f} {wall_height / 2:.4f} 0 0 0</pose>',
            '      <link name="link">',
            '        <collision name="collision">',
            '          <geometry>',
            f'            <box><size>{width:.4f} {depth:.4f} '
            f'{wall_height:.4f}</size></box>',
            '          </geometry>',
            '        </collision>',
            '        <visual name="visual">',
            '          <geometry>',
            f'            <box><size>{width:.4f} {depth:.4f} '
            f'{wall_height:.4f}</size></box>',
            '          </geometry>',
            '          <material>',
            '            <ambient>0.85 0.84 0.80 1</ambient>',
            '            <diffuse>0.85 0.84 0.80 1</diffuse>',
            '          </material>',
            '        </visual>',
            '      </link>',
            '    </model>',
            '',
        ]

    lines += [
        '  </world>',
        '</sdf>',
        '',
    ]
    return '\n'.join(lines)


def _write_preview(info, rectangles, spawn, path):
    image = Image.open(info['image_path']).convert('RGB')
    draw = ImageDraw.Draw(image)
    for c0, c1, r0, r1 in rectangles:
        draw.rectangle([c0, r0, c1, r1], outline=(255, 0, 0), width=1)

    res = info['resolution']
    ox, oy = info['origin']
    height = info['image'].shape[0]
    # 出生点在 map 系里是 (0,0)：world = map + spawn
    col = (0.0 - ox) / res
    row = height - 1 - (0.0 - oy) / res
    if 0 <= col < image.width and 0 <= row < image.height:
        draw.ellipse([col - 3, row - 3, col + 3, row + 3], fill=(0, 200, 0))

    os.makedirs(os.path.dirname(os.path.abspath(path)) or '.', exist_ok=True)
    image.save(path)


def main() -> int:
    parser = argparse.ArgumentParser(
        description='从灰度占据栅格图生成 Gazebo world（box 墙）')
    parser.add_argument('map', help='地图 YAML，或灰度图片（PGM/PNG/JPG）')
    parser.add_argument('-o', '--output', required=True, help='输出 .world 路径')
    parser.add_argument('--world-name', default='room_world_from_map')
    parser.add_argument('--resolution', type=float, default=0.05,
                        help='无 YAML 时的分辨率（m/cell）')
    parser.add_argument('--origin-x', type=float, default=0.0)
    parser.add_argument('--origin-y', type=float, default=0.0)
    parser.add_argument('--negate', type=int, default=0, choices=(0, 1))
    parser.add_argument('--occupied-thresh', type=float, default=0.65)
    parser.add_argument('--free-thresh', type=float, default=0.196)
    parser.add_argument('--spawn-x', type=float, default=-3.5,
                        help='map(0,0) 对应的 world x（默认出生点）')
    parser.add_argument('--spawn-y', type=float, default=2.0,
                        help='map(0,0) 对应的 world y（默认出生点）')
    parser.add_argument('--wall-height', type=float, default=1.5)
    parser.add_argument('--min-thickness', type=float, default=0.10,
                        help='墙最小厚度（m）；0 表示保持地图原始厚度')
    parser.add_argument('--min-component', type=int, default=10,
                        help='小于该格数的连通域视为噪声')
    parser.add_argument('--close', type=int, default=1,
                        help='闭运算迭代次数，用于补 1 格墙缝')
    parser.add_argument('--dilate', type=int, default=0,
                        help='额外膨胀格数（会加厚墙、压缩通道）')
    parser.add_argument('--close-outer', action='store_true',
                        help='沿占据区域外接矩形补一圈外墙')
    parser.add_argument('--voxel', action='store_true',
                        help='逐栅格生成 box（不清理/不合并/不补墙，用于快速验证）')
    parser.add_argument('--no-merge', action='store_true',
                        help='不合并矩形，严格不侵占自由空间')
    parser.add_argument('--preview', default='',
                        help='输出预览 PNG（红色为生成的墙）')
    args = parser.parse_args()

    info = _load_map(args.map, args)
    image = info['image']
    prob = ((255.0 - image) / 255.0 if not info['negate']
            else image / 255.0)
    wall = prob > info['occupied_thresh']
    raw_cells = int(wall.sum())

    if args.voxel:
        # 最直白的逻辑：每个 occupied 栅格一个 box，不做任何清理/合并/补墙
        wall = prob > info['occupied_thresh']
        rows, cols = np.where(wall)
        rectangles = [(int(c), int(c), int(r), int(r))
                      for r, c in zip(rows, cols)]
        boxes = [_rect_to_world(r, info, (args.spawn_x, args.spawn_y))
                 for r in rectangles]
    else:
        wall = _remove_small(wall, args.min_component)
        if args.close > 0:
            wall = ndimage.binary_closing(
                wall, structure=np.ones((3, 3), bool), iterations=args.close)
            wall = _remove_small(wall, args.min_component)
        if args.dilate > 0:
            wall = ndimage.binary_dilation(
                wall, structure=np.ones((3, 3), bool), iterations=args.dilate)

        if args.close_outer:
            wall = _close_outer_boundary(wall)

        rectangles = _extract_rectangles(wall)
        boxes = [_rect_to_world(r, info, (args.spawn_x, args.spawn_y))
                 for r in rectangles]
        if not args.no_merge:
            boxes = _merge_boxes(boxes, info['resolution'])
        boxes = _apply_min_thickness(boxes, args.min_thickness)

    world_text = _format_world(info, boxes, args, args.world_name)
    os.makedirs(os.path.dirname(os.path.abspath(args.output)) or '.',
                exist_ok=True)
    with open(args.output, 'w', encoding='utf-8') as f:
        f.write(world_text)

    spawn_col = int((0.0 - info['origin'][0]) / info['resolution'])
    spawn_row = int(image.shape[0] - 1
                    - (0.0 - info['origin'][1]) / info['resolution'])
    spawn_free = (0 <= spawn_row < image.shape[0]
                  and 0 <= spawn_col < image.shape[1]
                  and not wall[spawn_row, spawn_col])

    if args.preview:
        _write_preview(info, rectangles, (args.spawn_x, args.spawn_y),
                       args.preview)

    xs = [b[0] for b in boxes] + [b[2] for b in boxes]
    ys = [b[1] for b in boxes] + [b[3] for b in boxes]
    print(f'[map_to_world] image={info["image_path"]} '
          f'{image.shape[1]}x{image.shape[0]} @ {info["resolution"]} m/cell')
    print(f'[map_to_world] occupied cells: raw={raw_cells} '
          f'clean={int(wall.sum())} -> walls={len(boxes)}')
    if xs:
        print(f'[map_to_world] world bounds: x[{min(xs):.2f}, {max(xs):.2f}] '
              f'y[{min(ys):.2f}, {max(ys):.2f}]')
    print(f'[map_to_world] spawn: map(0,0) -> world'
          f'({args.spawn_x}, {args.spawn_y}), free={spawn_free}')
    print(f'[map_to_world] wrote {args.output}')
    if args.preview:
        print(f'[map_to_world] preview {args.preview}')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        print(f'[map_to_world] 失败：{exc}', file=sys.stderr)
        sys.exit(1)
