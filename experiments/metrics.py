#!/usr/bin/env python3
"""阶段五实验：指标采集与计算。

采集 /amcl_pose、/odom、/model_states（真值）、/cmd_vel、/pedestrian_*/gt_pose、/clock，
离线计算：定位误差（M3）、最小安全距离（M6）、碰撞判定（M5）、振荡、RTF（M8）。
机器人真值优先取 /model_states（Gazebo 实体位姿），避免里程计在碰撞打滑/复位后漂移。
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from gazebo_msgs.msg import ModelStates

from params import ROBOT_FOOTPRINT, PEDESTRIAN_RADIUS, MAP_TO_WORLD_OFFSET

# /odom（diff_drive）在 world 系，/amcl_pose 在 map 系；map = world + (0, +3.0)
ODOM_TO_MAP_OFFSET = (0.0, 3.0)


def quat_to_yaw(qx, qy, qz, qw):
    siny = 2.0 * (qw * qz + qx * qy)
    cosy = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny, cosy)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _point_segment_dist(px, py, ax, ay, bx, by):
    """点 (px,py) 到线段 ab 的最短距离。"""
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    cx, cy = ax + t * dx, ay + t * dy
    return math.hypot(px - cx, py - cy)


def point_in_polygon(px, py, poly):
    """射线法：点是否在多边形内（含边界）。"""
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and \
           (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi):
            inside = not inside
        j = i
    return inside


def dist_point_to_polygon(px, py, poly):
    """点 (px,py) 到多边形（顶点列表）的最短距离；点在内部返回 0。"""
    if point_in_polygon(px, py, poly):
        return 0.0
    n = len(poly)
    dmin = float('inf')
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        d = _point_segment_dist(px, py, ax, ay, bx, by)
        if d < dmin:
            dmin = d
    return dmin


def transform_footprint_to_world(pose_x, pose_y, pose_yaw):
    """把 base_footprint 足印（ROBOT_FOOTPRINT）变换到 world 系。"""
    c, s = math.cos(pose_yaw), math.sin(pose_yaw)
    out = []
    for fx, fy in ROBOT_FOOTPRINT:
        wx = pose_x + c * fx - s * fy
        wy = pose_y + s * fx + c * fy
        out.append((wx, wy))
    return out


class MetricsCollector(Node):
    """订阅导航相关话题，逐帧累积样本，供一次导航结束后计算指标。"""

    def __init__(self, pedestrian_ids=(1, 2, 3)):
        super().__init__('experiment_metrics_collector')

        self.amcl = None       # (x, y, yaw) map 系
        self.odom = None       # (x, y, yaw) world 系（轮式里程计，碰撞打滑会漂移）
        self.gt = None         # (x, y, yaw) Gazebo 真值 world 系（/model_states）
        self.cmd_wz = 0.0
        self.peds = {}         # pid -> (x, y) world 系
        self.sim_time = None   # 最近 /clock（秒）
        self.wall_time = None  # 对应墙钟（秒）

        # 采样缓冲：每帧 [t_sim, amcl_x, amcl_y, amcl_yaw,
        #                    robot_x, robot_y, robot_yaw（真值优先）, wz,
        #                    min_ped_dist]  —— min_ped_dist 为"足迹到行人表面"最小距离
        self.samples = []
        self.prev_wz_sign = 0
        self.osc_count = 0
        self._last_amcl = None
        # 每个行人的历史最小间距（诊断碰撞具体来自哪个行人）
        self.ped_min = {}

        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 self._amcl_cb, 10)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        # Gazebo 真值：/model_states 由 world 中 libgazebo_ros_state.so 发布，
        # 复位（/set_entity_state）后仍反映真实位姿，用于替代里程计做真值
        self.create_subscription(ModelStates, '/model_states', self._models_cb, 10)
        self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)
        # Gazebo 的 /clock 以 best_effort 发布，用默认 reliable 订阅收不到
        self.create_subscription(
            Clock, 'clock', self._clock_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        for pid in pedestrian_ids:
            self.create_subscription(
                PoseStamped, f'/pedestrian_{pid}/gt_pose',
                lambda m, p=pid: self._ped_cb(m, p), 10)

    def _amcl_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.amcl = (p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _odom_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.odom = (p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _models_cb(self, m):
        try:
            i = list(m.name).index('diff_chassis')
        except ValueError:
            return
        p = m.pose[i]
        self.gt = (p.position.x, p.position.y,
                   quat_to_yaw(p.orientation.x, p.orientation.y,
                               p.orientation.z, p.orientation.w))

    def _robot_xyyaw(self):
        """优先 Gazebo 真值，退化为里程计。"""
        return self.gt if self.gt is not None else self.odom

    def _cmd_cb(self, m):
        self.cmd_wz = m.angular.z
        sign = 1 if self.cmd_wz > 0.05 else (-1 if self.cmd_wz < -0.05 else 0)
        if self.prev_wz_sign != 0 and sign != 0 and sign != self.prev_wz_sign:
            self.osc_count += 1
        if sign != 0:
            self.prev_wz_sign = sign

    def _ped_cb(self, m, pid):
        self.peds[pid] = (m.pose.position.x, m.pose.position.y)

    def _clock_cb(self, m):
        self.sim_time = m.clock.sec + m.clock.nanosec * 1e-9
        self.wall_time = time.time()

    def _ped_clearances(self):
        """各行人到机器人足印表面的间距（m）；无数据返回空 dict。"""
        rp = self._robot_xyyaw()
        if rp is None or not self.peds:
            return {}
        poly = transform_footprint_to_world(rp[0], rp[1], rp[2])
        return {pid: dist_point_to_polygon(px, py, poly) - PEDESTRIAN_RADIUS
                for pid, (px, py) in self.peds.items()}

    def _min_ped_dist(self):
        """机器人在 odom 位姿下，足印到最近行人表面的最小距离；无数据返回 None。"""
        d = self._ped_clearances()
        return min(d.values()) if d else None

    def reset(self):
        self.samples = []
        self.osc_count = 0
        self.prev_wz_sign = 0
        self._last_amcl = None
        self.ped_min = {}

    def sample(self):
        # 只记录 amcl_pose 新鲜帧，避免 0.25m/0.2rad 量化更新与高频位姿的时域错位
        rp = self._robot_xyyaw()
        if self.amcl is None or rp is None or self.sim_time is None:
            return
        key = (self.amcl[0], self.amcl[1], self.amcl[2])
        if self._last_amcl == key:
            return
        self._last_amcl = key
        clear = self._ped_clearances()
        for pid, c in clear.items():
            if c < self.ped_min.get(pid, float('inf')):
                self.ped_min[pid] = c
        d = min(clear.values()) if clear else None
        self.samples.append([
            self.sim_time, self.amcl[0], self.amcl[1], self.amcl[2],
            rp[0], rp[1], rp[2], self.cmd_wz,
            d if d is not None else float('nan'),
        ])

    # ------------------------------------------------------------------
    # 指标汇总
    # ------------------------------------------------------------------
    def metrics(self, sim_t0=None, sim_t1=None, wall_t0=None, wall_t1=None):
        if not self.samples:
            return None
        pos_errs, yaw_errs, ped_dists = [], [], []
        for s in self.samples:
            ex = s[1] - (s[4] + ODOM_TO_MAP_OFFSET[0])
            ey = s[2] - (s[5] + ODOM_TO_MAP_OFFSET[1])
            pos_errs.append(math.hypot(ex, ey))
            yaw_errs.append(abs(normalize_angle(s[3] - s[6])))
            if not math.isnan(s[8]):
                ped_dists.append(s[8])

        m = {
            'n': len(self.samples),
            'pos_err_mean': sum(pos_errs) / len(pos_errs),
            'pos_err_max': max(pos_errs),
            'yaw_err_mean_deg': math.degrees(sum(yaw_errs) / len(yaw_errs)),
            'yaw_err_max_deg': math.degrees(max(yaw_errs)),
            'osc_count': self.osc_count,
            'min_ped_dist': min(ped_dists) if ped_dists else float('nan'),
            'collision': (min(ped_dists) < 0.0) if ped_dists else False,
        }
        # 逐行人的历史最小间距（诊断用）
        for pid, c in self.ped_min.items():
            m[f'min_ped_dist_p{pid}'] = c

        # RTF（M8）：仿真时间增量 / 墙钟时间增量
        if sim_t0 is not None and sim_t1 is not None and \
           wall_t0 is not None and wall_t1 is not None and wall_t1 > wall_t0:
            m['rtf'] = (sim_t1 - sim_t0) / (wall_t1 - wall_t0)
        else:
            m['rtf'] = float('nan')
        return m
