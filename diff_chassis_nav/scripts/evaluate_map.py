#!/usr/bin/env python3
"""评估阶段三建图精度（对照任务规划书 M1 / M2）。

M1 建图精度：地图墙线（occupied 栅格）与真值墙线的平均偏差，目标 <= 0.10 m
M2 建图完整性：可行走区域中地图标记为 free 的比例，目标 >= 95%

坐标说明：
  - 真值几何用 Gazebo 世界坐标（与 restaurant.world 一致，原点 = 房间中心）
  - 地图 PGM 用 map 坐标系，map 原点 = 机器人 spawn 位置 = Gazebo (0, -3.0)
  - 因此 Gazebo(x, y) == map(x, y + 3.0)
"""

import sys

import numpy as np


def read_pgm(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5', '仅支持 P5 (rawbits) PGM'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        maxval = int(f.readline().strip())
        data = np.frombuffer(f.read(), dtype=np.uint8)
    return data.reshape(h, w), maxval


def main(pgm_path, yaml_path):
    # ---- 地图元数据（从 yaml 读取，地图重新生成后原点会变） ----
    with open(yaml_path) as f:
        meta = {}
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(x) for x in
              meta['origin'].strip('[]').split(',')[:2]]  # map 系左下角

    img, maxval = read_pgm(pgm_path)
    h, w = img.shape

    # 颜色映射（ROS map_server trinary，negate=0）：
    #   254(白) = free(0)，0(黑) = occupied(100)，205(灰) = unknown(-1)
    # （已由 slam_toolbox /map 输出与 PGM 值的对应关系实测确认）
    occupied = img == 0
    free = img == 254
    unknown = (img != 0) & (img != 254)

    print(f'地图尺寸: {w} x {h} 像素 @ {res} m/pix '
          f'= {w * res:.2f} x {h * res:.2f} m')
    print(f'栅格统计: occupied={occupied.sum()}, '
          f'free={free.sum()}, unknown={unknown.sum()} '
          f'(unknown 占比 {unknown.mean() * 100:.1f}%)')

    # occupied 栅格中心 -> Gazebo 世界坐标
    rs, cs = np.where(occupied)  # 行、列
    gx_occ = ox + (cs + 0.5) * res
    gy_occ = (oy + (h - 1 - rs + 0.5) * res) - 3.0

    # ---- 真值几何（Gazebo 世界坐标） ----
    # 房间内墙矩形
    room = [-4.55, 4.55, -4.85, 4.85]  # xmin, xmax, ymin, ymax

    # 静态障碍矩形 [xmin, xmax, ymin, ymax]
    # 吧台 y 延伸到北墙(4.85)：吧台背面与墙之间 0.55m 缝隙，机器人不可达且
    # 非设计通道（restaurant.world 通道清单不含此缝隙），M2 评估时排除。
    obstacles = [
        [-2.0, 2.0, 3.4, 4.85],  # 吧台（含背面靠墙缝隙）
    ]
    for cx in (-2.35, 0.0, 2.35):
        for cy in (-1.6, 1.6):
            obstacles.append([cx - 0.35, cx + 0.35, cy - 0.35, cy + 0.35])

    # ---- M1: 墙线偏差（房间 4 条内墙边） ----
    # 北墙 x∈[-2,2] 段被吧台(y∈[3.4,4.3])物理遮挡，激光不可见，评估时排除，
    # 只评估吧台两侧可见段，避免把"正确遮挡"误判为建图偏差。
    N = 200
    xs = np.linspace(room[0], room[1], N)
    ys = np.linspace(room[2], room[3], N)
    north_x = np.concatenate([
        np.linspace(room[0], -2.0, N // 2),
        np.linspace(2.0, room[1], N // 2),
    ])
    walls = {
        '北墙(可见段)': (north_x, np.full(len(north_x), room[3])),
        '南墙': (xs, np.full(N, room[2])),
        '东墙': (np.full(N, room[1]), ys),
        '西墙': (np.full(N, room[0]), ys),
    }

    print('\n[M1] 墙线偏差（采样点到最近 occupied 栅格的距离）:')
    all_dev = []
    for name, (wx, wy) in walls.items():
        # 每条墙线采样点 -> 最近 occupied 栅格距离
        d = np.full(len(wx), np.inf)
        for i in range(len(wx)):
            dist = np.hypot(gx_occ - wx[i], gy_occ - wy[i])
            d[i] = dist.min()
        mean_d = d.mean()
        all_dev.append(d)
        print(f'  {name}: 平均偏差 {mean_d * 100:.2f} cm, '
              f'最大 {d.max() * 100:.2f} cm')
    all_dev = np.concatenate(all_dev)
    print(f'  => 整体平均偏差 {all_dev.mean() * 100:.2f} cm '
          f'(目标 <= 10.00 cm, {"达标" if all_dev.mean() <= 0.10 else "未达标"})')

    # ---- M2: 可行走区域覆盖率 ----
    # 房间内均匀采样，剔除障碍内部点
    gx_s = np.linspace(room[0], room[1], 300)
    gy_s = np.linspace(room[2], room[3], 300)
    GX, GY = np.meshgrid(gx_s, gy_s)
    walkable = np.ones(GX.shape, dtype=bool)
    for (xmin, xmax, ymin, ymax) in obstacles:
        inside = (GX >= xmin) & (GX <= xmax) & (GY >= ymin) & (GY <= ymax)
        walkable &= ~inside

    # 采样点 -> 地图栅格
    mx = GX
    my = GY + 3.0  # Gazebo -> map 系
    c = np.clip(((mx - ox) / res - 0.5).astype(int), 0, w - 1)
    r = np.clip(((h - 1) - (my - oy) / res + 0.5).astype(int), 0, h - 1)

    sample_free = free[r, c]
    sample_occ = occupied[r, c]
    n_walk = walkable.sum()
    n_free = (walkable & sample_free).sum()
    n_blocked = (walkable & sample_occ).sum()
    coverage = n_free / n_walk

    print(f'\n[M2] 可行走区域覆盖率:')
    print(f'  可行走采样点 {n_walk}, 其中 free {n_free} ({coverage * 100:.2f}%), '
          f'被误标为障碍 {n_blocked} ({n_blocked / n_walk * 100:.2f}%)')
    print(f'  => 覆盖率 {coverage * 100:.2f}% '
          f'(目标 >= 95.00%, {"达标" if coverage >= 0.95 else "未达标"})')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        pgm = '/home/lzy/ros2_robot/diff_chassis_nav/maps/restaurant.pgm'
        yaml = '/home/lzy/ros2_robot/diff_chassis_nav/maps/restaurant.yaml'
    else:
        pgm = sys.argv[1]
        yaml = sys.argv[2] if len(sys.argv) > 2 else pgm.replace('.pgm', '.yaml')
    main(pgm, yaml)
