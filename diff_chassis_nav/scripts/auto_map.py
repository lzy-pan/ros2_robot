#!/usr/bin/env python3
"""阶段三：自动建图航点跟随脚本。

让机器人在餐厅场景内沿预设航点匀速移动，配合 slam_toolbox 完成二维建图。
航点基于 restaurant.world 真值（通道中心线），用 TF(odom->base_footprint)
做纯几何反馈控制（转向对齐 + 前进），低速 0.25 m/s 保证扫描密度。

用法：
    ros2 run diff_chassis_nav auto_map.py

完成后地图用 map_saver 保存：
    ros2 run nav2_map_server map_saver_cli -f <path>/restaurant
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener

# 机器人 spawn 位置（Gazebo 世界坐标，与 restaurant.launch.py 一致）
START = (0.0, -3.0)

# 航点（Gazebo 世界坐标，单位 m），沿餐厅通道中心线覆盖全区域
# 外围一圈（西墙/北墙吧台/东墙/南墙）+ 内圈纵贯（桌椅间纵向通道 A/B）
WAYPOINTS = [
    (0.0, -3.0),   # 起点（南侧主通道）
    (-3.6, -3.0),  # 南侧向西 → 西墙-桌通道南端
    (-3.6, 2.7),   # 西墙-桌通道向北（扫西墙）
    (0.0, 2.7),    # 桌-吧台通道向东（扫吧台南缘）
    (3.6, 2.7),    # 继续向东（扫北墙东段）
    (3.6, -3.0),   # 东墙-桌通道向南（扫东墙）
    (0.0, -3.0),   # 主通道回到中间（扫南墙）
    (-1.175, -3.0),  # 纵向通道 A 南端
    (-1.175, 2.7),   # 纵向通道 A 向北（扫西列餐桌内侧）
    (0.0, 2.7),      # 横移
    (1.175, 2.7),    # 纵向通道 B 北端
    (1.175, -3.0),   # 纵向通道 B 向南（扫东列餐桌内侧）
    (0.0, -3.0),     # 回到起点（闭环）
]

ARRIVE_TOL = 0.15       # 到达判定距离 (m)
HEADING_TOL = 0.15      # 朝向对齐容差 (rad)
MAX_LIN = 0.25          # 建图线速度 (m/s)
MAX_ANG = 0.8           # 转向角速度 (rad/s)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class AutoMapper(Node):
    def __init__(self):
        super().__init__('auto_mapper')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.wp_idx = 0
        self.get_logger().info(f'共 {len(WAYPOINTS)} 个航点，开始建图')
        self.create_timer(0.05, self.control)

    def get_pose(self):
        """返回 base_footprint 在 odom 系的 (x, y, yaw)。"""
        try:
            t = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', rclpy.time.Time())
            q = t.transform.rotation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny, cosy)
            return (t.transform.translation.x,
                    t.transform.translation.y, yaw)
        except Exception:
            return None

    def control(self):
        pose = self.get_pose()
        if pose is None:
            return
        x, y, yaw = pose

        if self.wp_idx >= len(WAYPOINTS):
            self.pub.publish(Twist())
            return

        gx, gy = WAYPOINTS[self.wp_idx]
        # Gazebo 世界坐标 -> odom 坐标（odom 原点 = 机器人 spawn 位置）
        gx_o = gx - START[0]
        gy_o = gy - START[1]

        dx = gx_o - x
        dy = gy_o - y
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        err_yaw = normalize_angle(target_yaw - yaw)

        msg = Twist()
        if dist < ARRIVE_TOL:
            self.wp_idx += 1
            self.get_logger().info(
                f'到达航点 {self.wp_idx}/{len(WAYPOINTS)} '
                f'(剩余 {len(WAYPOINTS) - self.wp_idx})')
            if self.wp_idx >= len(WAYPOINTS):
                self.get_logger().info('建图路径完成，可保存地图')
        elif abs(err_yaw) > HEADING_TOL:
            msg.angular.z = MAX_ANG * (1.0 if err_yaw > 0 else -1.0)
        else:
            msg.linear.x = min(MAX_LIN, 0.8 * dist)
            msg.angular.z = 2.0 * err_yaw
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AutoMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
