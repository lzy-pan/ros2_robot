#!/usr/bin/env python3
"""阶段四 baseline：静态场景下跑三类基准任务，记录成功率 / 定位误差 / 振荡。

用法（需先 source ROS + 工作空间，且 nav.launch.py 已运行）：
    python3 run_baseline.py [--output baseline.csv]

指标口径：
  - 成功率：NavigateToPose 结果 == SUCCEEDED（到达 start 后跑 goal 这一段）
  - 定位误差：|/amcl_pose(map系) - 真值(map系)| 的平移/航向误差。
    真值取 /odom（diff_drive 插件，Gazebo 无滑移 → 近似真值），但 /odom 在
    Gazebo world 系（原点=房间中心），需按固定偏移换算到 map 系（见 ODOM_TO_MAP_OFFSET）。
  - 振荡：/cmd_vel 角速度符号翻转次数（|wz| > 0.05 rad/s 计为一次有效翻转）
"""
import argparse
import csv
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry


# /odom（diff_drive 插件）在 Gazebo world 系（原点=房间中心），而 /amcl_pose 与
# 任务坐标在 map 系（原点=spawn 点 Gazebo(0,-3.0)）。两者仅相差一个固定平移：
#     map = world + (0, +3.0)
# 因为底盘 spawn 在 Gazebo y=-3.0，且建图时 map 原点 = 机器人初始位姿 = spawn 点。
# 把 /odom 从 world 系换算到 map 系时需加该偏移。
ODOM_TO_MAP_OFFSET = (0.0, 3.0)

# 基准任务（map 系坐标；由 tasks.yaml 的 Gazebo 坐标 y+3.0 换算）
TASKS = [
    {'id': 'straight_channel', 'type': '直通道',
     'start': (-3.3, 3.0, 0.0), 'goal': (2.2, 3.0, 0.0)},
    {'id': 'corner', 'type': '拐角',
     'start': (-1.175, -0.5, 0.0), 'goal': (3.6, 6.5, 0.0)},
    {'id': 'narrow_passage', 'type': '窄通道',
     'start': (-3.6, 6.5, 0.0), 'goal': (-3.6, -0.5, 0.0)},
]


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


class BaselineRunner(Node):
    def __init__(self):
        super().__init__('baseline_runner')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.amcl = None       # (x, y, yaw)
        self.odom = None       # (x, y, yaw)
        self.cmd_wz = 0.0
        self.samples = []      # [t, amcl_x, amcl_y, amcl_yaw, odom_x, odom_y, odom_yaw, wz]
        self.prev_wz_sign = 0
        self.osc_count = 0
        self._last_amcl = None  # 用于只记录 amcl 新鲜帧（去量化错位）

        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose',
                                 self._amcl_cb, 10)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(Twist, 'cmd_vel', self._cmd_cb, 10)

    def _amcl_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.amcl = (p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _odom_cb(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.odom = (p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _cmd_cb(self, m):
        self.cmd_wz = m.angular.z
        sign = 1 if self.cmd_wz > 0.05 else (-1 if self.cmd_wz < -0.05 else 0)
        if self.prev_wz_sign != 0 and sign != 0 and sign != self.prev_wz_sign:
            self.osc_count += 1
        if sign != 0:
            self.prev_wz_sign = sign

    def _sample(self):
        # 只记录 amcl_pose 新鲜帧：/amcl_pose 每 0.25m / 0.2rad 才更新一次（量化），
        # 若与 50Hz 的 /odom 逐帧对齐会引入时域错位，造成虚假的定位误差。
        if self.amcl is None or self.odom is None:
            return
        key = (self.amcl[0], self.amcl[1], self.amcl[2])
        if self._last_amcl == key:
            return
        self._last_amcl = key
        self.samples.append([
            time.time(), self.amcl[0], self.amcl[1], self.amcl[2],
            self.odom[0], self.odom[1], self.odom[2], self.cmd_wz,
        ])

    def go_to(self, x, y, yaw=0.0, timeout=120.0):
        """发送 NavigateToPose，采样期间记录数据；返回 (status, duration)。"""
        if not self._client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('navigate_to_pose action server 不可用')
            return 'SERVER_UNAVAILABLE', 0.0

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.samples = []
        self.osc_count = 0
        self.prev_wz_sign = 0
        self._last_amcl = None

        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            return 'REJECTED', 0.0

        t0 = time.time()
        result_future = goal_handle.get_result_async()
        while not result_future.done():
            self._sample()
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > timeout:
                goal_handle.cancel_goal_async()
                return 'TIMEOUT', time.time() - t0

        self._sample()
        duration = time.time() - t0
        result_future.result()  # 确保完成
        status = goal_handle.status  # action_msgs/GoalStatus，4 = SUCCEEDED
        return ('SUCCEEDED' if status == 4 else f'STATUS_{status}'), duration

    def metrics(self):
        if not self.samples:
            return None
        pos_errs = []
        yaw_errs = []
        for s in self.samples:
            ex = s[1] - (s[4] + ODOM_TO_MAP_OFFSET[0])  # amcl_x - odom_x(map系)
            ey = s[2] - (s[5] + ODOM_TO_MAP_OFFSET[1])  # amcl_y - odom_y(map系)
            pos_errs.append(math.hypot(ex, ey))
            yaw_errs.append(abs(normalize_angle(s[3] - s[6])))  # amcl_yaw - odom_yaw
        return {
            'n': len(self.samples),
            'pos_err_mean': sum(pos_errs) / len(pos_errs),
            'pos_err_max': max(pos_errs),
            'yaw_err_mean': math.degrees(sum(yaw_errs) / len(yaw_errs)),
            'yaw_err_max': math.degrees(max(yaw_errs)),
            'osc_count': self.osc_count,
        }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default='baseline.csv')
    args = parser.parse_args()

    rclpy.init()
    runner = BaselineRunner()

    # 等待首帧数据
    for _ in range(20):
        rclpy.spin_once(runner, timeout_sec=0.1)
        if runner.amcl is not None and runner.odom is not None:
            break

    print(f"{'任务':<18}{'类型':<6}{'结果':<16}{'耗时s':<8}"
          f"{'位置误差均值/m':<14}{'位置误差最大/m':<14}"
          f"{'航向误差均值°':<12}{'航向误差最大°':<12}{'振荡次数':<6}")
    rows = []

    for t in TASKS:
        # 先到 start（不统计），再跑 start->goal 这一段
        st, _ = runner.go_to(*t['start'])
        if st != 'SUCCEEDED':
            print(f"{t['id']:<18}{t['type']:<6}  到 start 失败({st})")
            continue
        status, dur = runner.go_to(*t['goal'])
        m = runner.metrics() or {}
        print(f"{t['id']:<18}{t['type']:<6}{status:<16}{dur:<8.1f}"
              f"{m.get('pos_err_mean', 0):<14.4f}{m.get('pos_err_max', 0):<14.4f}"
              f"{m.get('yaw_err_mean', 0):<12.3f}{m.get('yaw_err_max', 0):<12.3f}"
              f"{m.get('osc_count', 0):<6d}")
        rows.append({
            'task': t['id'], 'type': t['type'], 'status': status,
            'duration_s': round(dur, 2),
            'pos_err_mean_m': round(m.get('pos_err_mean', 0), 4),
            'pos_err_max_m': round(m.get('pos_err_max', 0), 4),
            'yaw_err_mean_deg': round(m.get('yaw_err_mean', 0), 3),
            'yaw_err_max_deg': round(m.get('yaw_err_max', 0), 3),
            'osc_count': m.get('osc_count', 0),
        })

    if rows:
        with open(args.output, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        print(f"\n已写入 {args.output}")

    runner.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
