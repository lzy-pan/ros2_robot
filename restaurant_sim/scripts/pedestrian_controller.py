#!/usr/bin/env python3
"""动态行人控制器（阶段二/五，方案 B）。

读取 scenarios.yaml，spawn 行人模型并沿闭合折线路径以恒定速度移动。

阶段五改造点：
  1) 解析式轨迹：按闭合路径累计弧长精确计算行人位置（不再依赖 open-loop
     计时器切换航点，消除累计漂移），因此行人位置即"真值"。
  2) 随机相位：`seed` 参数控制每个行人在环路内的起始相位（初始弧长偏移），
     固定 seed 可复现。运行中修改 `seed` 参数会触发重新随机化并用
     `set_model_state` 把行人传送到新相位（用于每组实验的重复）。
  3) 真值位姿话题：发布 `/pedestrian_<id>/gt_pose`（frame_id=world，与 /odom
     同坐标系，无需偏移），供 M6 最小安全距离离线计算。
  4) 行人是 kinematic 圆柱（r=0.22 m），由 planar_move 按 cmd_vel 平移，
     不受碰撞力影响（不会被机器人撞动），故解析位置即物理真值。

用法：
    ros2 run restaurant_sim pedestrian_controller.py \
        --ros-args -p scenario_file:=<path> -p seed:=0

运行中复位（每组重复前调用，例如 seed=42）：
    ros2 param set /pedestrian_controller seed 42
"""

import bisect
import math
import os
import random

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetModelState
from gazebo_msgs.msg import ModelState
from geometry_msgs.msg import Pose, Point, Quaternion, Twist, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from ament_index_python.packages import get_package_share_directory
import yaml


def quat_from_yaw(yaw):
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class LoopPath:
    """闭合折线路径的解析几何：给定累计弧长 d，返回 (x, y, 航向)。"""

    def __init__(self, waypoints):
        self.pts = [(float(w['x']), float(w['y'])) for w in waypoints]
        n = len(self.pts)
        self.seg_len = []
        self.seg_dir = []  # 单位方向向量 (dx, dy)
        self.cum = [0.0]   # 累计弧长，cum[i] = 到第 i 个航点的累计长度
        for i in range(n):
            j = (i + 1) % n
            x0, y0 = self.pts[i]
            x1, y1 = self.pts[j]
            dx, dy = x1 - x0, y1 - y0
            length = math.hypot(dx, dy)
            if length < 1e-6:
                length = 1e-6
            self.seg_len.append(length)
            self.seg_dir.append((dx / length, dy / length))
            self.cum.append(self.cum[-1] + length)
        self.total = self.cum[-1]

    def at(self, d):
        """弧长 d（已对环路取模）→ (x, y, yaw)，yaw 为当前段方向角。"""
        d = d % self.total
        i = bisect.bisect_right(self.cum, d) - 1
        i = max(0, min(i, len(self.seg_len) - 1))
        frac = d - self.cum[i]
        x0, y0 = self.pts[i]
        dx, dy = self.seg_dir[i]
        return x0 + dx * frac, y0 + dy * frac, math.atan2(dy, dx)


class PedestrianController(Node):
    def __init__(self):
        super().__init__('pedestrian_controller')

        self.declare_parameter('scenario_file', '')
        self.declare_parameter('seed', 0)
        # 统一速度覆盖（m/s）：>0 时所有行人按此速度移动（阶段五 v_p 因子）；<=0 用各自速度
        self.declare_parameter('speed_override', -1.0)
        scenario_file = self.get_parameter('scenario_file').value
        if not scenario_file:
            scenario_file = os.path.join(
                get_package_share_directory('restaurant_sim'),
                'config', 'scenarios.yaml')

        with open(scenario_file, 'r') as f:
            scenario = yaml.safe_load(f)

        # 行人礼让：默认值取自 scenarios.yaml 的 pedestrian_yield 段，可被命令行参数覆盖
        y = scenario.get('pedestrian_yield') or {}
        self.declare_parameter('yield_enable', bool(y.get('enable', True)))
        self.declare_parameter('yield_slow_dist', float(y.get('slow_dist', 1.5)))
        self.declare_parameter('yield_stop_dist', float(y.get('stop_dist', 0.85)))
        # 侧身让路：停步超过 side_time 秒后横向让开 side_dist 米，避免与机器人互等死锁
        self.declare_parameter('yield_side_time', float(y.get('side_time', 2.0)))
        self.declare_parameter('yield_side_dist', float(y.get('side_dist', 0.45)))

        self.update_rate = float(scenario.get('update_rate', 20.0))
        self.pedestrians = scenario['pedestrians']

        # 解析式环路 + 速度表
        self.paths = {p['id']: LoopPath(p['waypoints']) for p in self.pedestrians}
        self.speed = {p['id']: float(p['speed']) for p in self.pedestrians}

        # 状态：相位（初始弧长偏移）+ 参考起始时间 + 有效速度
        self.phase = {}
        self.t0 = {}
        self.eff_speed = {}
        # 礼让所需的机器人位姿（/odom，world 系）与行人实际弧长（积分推进）
        self.robot_xy = None
        self.arc = {}
        self._last_step = None
        # 侧身让路状态：横向偏移（m）与连续停步时长（s）
        self.offset = {p['id']: 0.0 for p in self.pedestrians}
        self.stop_time = {p['id']: 0.0 for p in self.pedestrians}
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)

        model_dir = os.path.join(
            get_package_share_directory('restaurant_sim'), 'models', 'pedestrian')
        with open(os.path.join(model_dir, 'model.sdf'), 'r') as f:
            self.model_xml = f.read()

        self.spawn_cli = self.create_client(SpawnEntity, '/spawn_entity')
        self.set_state_cli = self.create_client(SetModelState, '/gazebo/set_model_state')

        # id -> cmd_vel publisher / gt_pose publisher
        self.pubs = {}
        self.gt_pubs = {}
        self.spawned = False

        # 运行中修改 seed → 重新随机化相位 + 传送
        self.add_on_set_parameters_callback(self._on_param)

        self.get_logger().info(
            f'加载 {len(self.pedestrians)} 个行人，update_rate={self.update_rate} Hz')

        self.create_timer(1.0, self.try_spawn)

    # ------------------------------------------------------------------
    # 相位 / 随机
    # ------------------------------------------------------------------
    def _apply_seed(self, seed):
        rng = random.Random(seed)
        now = self.get_clock().now()
        override = self.get_parameter('speed_override').value
        for p in self.pedestrians:
            pid = p['id']
            total = self.paths[pid].total
            self.phase[pid] = rng.uniform(0.0, total)
            self.arc[pid] = self.phase[pid]
            self.t0[pid] = now
            self.eff_speed[pid] = float(override) if override > 0.0 else self.speed[pid]
            self.offset[pid] = 0.0
            self.stop_time[pid] = 0.0
            if pid not in self.gt_pubs:
                self.gt_pubs[pid] = self.create_publisher(
                    PoseStamped, f'/pedestrian_{pid}/gt_pose', 10)

    def _on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'seed' and p.type_ == Parameter.Type.INTEGER:
                self.get_logger().info(f'收到 seed={p.value}，重新随机化行人相位')
                self.reseed(p.value)
        return SetParametersResult(successful=True)

    def reseed(self, seed):
        self._apply_seed(seed)
        if not self.spawned:
            return
        for p in self.pedestrians:
            pid = p['id']
            x, y, yaw = self.paths[pid].at(self.phase[pid])
            self._teleport(f'pedestrian_{pid}', x, y, yaw)

    # ------------------------------------------------------------------
    # spawn / 传送 / 控制
    # ------------------------------------------------------------------
    def try_spawn(self):
        if self.spawned:
            return
        if not self.spawn_cli.service_is_ready():
            return

        self._apply_seed(self.get_parameter('seed').value)

        for p in self.pedestrians:
            pid = p['id']
            name = f'pedestrian_{pid}'
            topic = f'/pedestrian_{pid}/cmd_vel'
            x, y, yaw = self.paths[pid].at(self.phase[pid])

            # 替换占位符：独立话题（避免与机器人 /cmd_vel 冲突）+ 独立插件名
            # （libgazebo_ros_planar_move.so 用插件名作为 ROS 节点名，重名会冲突）
            xml = self.model_xml.replace('__CMD_TOPIC__', topic)
            xml = xml.replace('__PLUGIN_NAME__', f'planar_move_{pid}')

            req = SpawnEntity.Request()
            req.name = name
            req.xml = xml
            # 模型朝向固定为 yaw=0：planar_move 会把 cmd_vel 的 linear.x/y 按模型
            # 当前朝向旋转后再施加（实测 yaw=90° 时 +y 指令变成 -x 移动）。
            # 行人用圆柱近似、绕 z 轴旋转对称，朝向无视觉意义，故统一置 0，
            # 使世界系速度指令与模型系一致，位置严格贴合解析路径。
            req.initial_pose = Pose(
                position=Point(x=x, y=y, z=0.0),
                orientation=quat_from_yaw(0.0))
            self.spawn_cli.call_async(req)

            self.pubs[pid] = self.create_publisher(Twist, topic, 10)
            self.get_logger().info(f'已 spawn {name} @ ({x:.2f}, {y:.2f}) 相位={self.phase[pid]:.2f}')

        self.spawned = True
        period = 1.0 / self.update_rate
        self.create_timer(period, self.step)

    def _teleport(self, name, x, y, yaw):
        if not self.set_state_cli.service_is_ready():
            self.get_logger().warn('set_model_state 服务不可用，跳过传送')
            return
        req = SetModelState.Request()
        req.model_state = ModelState()
        req.model_state.model_name = name
        req.model_state.pose = Pose(
            position=Point(x=x, y=y, z=0.0),
            orientation=quat_from_yaw(0.0))
        req.model_state.reference_frame = 'world'
        self.set_state_cli.call_async(req)

    def step(self):
        now = self.get_clock().now()
        if self._last_step is None:
            self._last_step = now
        dt = min((now - self._last_step).nanoseconds * 1e-9, 0.2)
        self._last_step = now

        slow = float(self.get_parameter('yield_slow_dist').value)
        side_time = float(self.get_parameter('yield_side_time').value)
        side_dist = float(self.get_parameter('yield_side_dist').value)
        yield_on = bool(self.get_parameter('yield_enable').value)

        for p in self.pedestrians:
            pid = p['id']
            speed = self.eff_speed[pid]
            x0, y0, yaw0 = self.paths[pid].at(self.arc[pid])
            d = self.robot_dist(x0, y0)

            # 礼让因子：机器人距离近 → 线性减速 → 停步
            factor = self.yield_factor(pid)
            # 连续停步计时：机器人不再逼近后清零
            if factor < 0.05:
                self.stop_time[pid] += dt
            else:
                self.stop_time[pid] = 0.0

            # 侧身让路：停步超过 side_time 且机器人仍在 slow 范围内 →
            # 沿路径法向朝远离机器人的一侧让开，打破"行人等机器人 / 机器人等行人"的死锁
            target = 0.0
            if yield_on and d < slow and self.stop_time[pid] >= side_time:
                nx0, ny0 = -math.sin(yaw0), math.cos(yaw0)
                side = 1.0 if ((self.robot_xy[0] - x0) * nx0 +
                               (self.robot_xy[1] - y0) * ny0) > 0 else -1.0
                target = -side * side_dist
                # 让开大半后允许缓慢继续前行，避免一直贴着机器人不动
                if abs(self.offset[pid]) > 0.7 * side_dist:
                    factor = max(factor, 0.6)

            old = self.offset[pid]
            step_limit = 0.25 * dt
            if target > old:
                self.offset[pid] = min(target, old + step_limit)
            else:
                self.offset[pid] = max(target, old - step_limit)
            off = self.offset[pid]
            off_dot = (off - old) / dt if dt > 1e-6 else 0.0

            self.arc[pid] = (self.arc[pid] + speed * factor * dt) % self.paths[pid].total
            x, y, yaw = self.paths[pid].at(self.arc[pid])
            nx, ny = -math.sin(yaw), math.cos(yaw)
            x, y = x + nx * off, y + ny * off

            # cmd_vel：世界系速度（模型朝向固定 yaw=0，故与模型系等价）
            v = speed * factor
            msg = Twist()
            msg.linear.x = v * math.cos(yaw) + nx * off_dot
            msg.linear.y = v * math.sin(yaw) + ny * off_dot
            msg.angular.z = 0.0
            self.pubs[pid].publish(msg)

            # 真值位姿（含侧让偏移）
            g = PoseStamped()
            g.header = Header(frame_id='world', stamp=now.to_msg())
            g.pose.position = Point(x=x, y=y, z=0.0)
            g.pose.orientation = quat_from_yaw(yaw)
            self.gt_pubs[pid].publish(g)

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.robot_xy = (p.x, p.y)

    def robot_dist(self, x, y):
        """行人（路径点）到机器人中心的水平距离；未收到 /odom 时视为无穷远。"""
        if self.robot_xy is None:
            return float('inf')
        return math.hypot(x - self.robot_xy[0], y - self.robot_xy[1])

    def yield_factor(self, pid):
        """行人到机器人的距离 → 速度倍率（1.0 全速，0.0 停步）。"""
        if not self.get_parameter('yield_enable').value or self.robot_xy is None:
            return 1.0
        slow = float(self.get_parameter('yield_slow_dist').value)
        stop = float(self.get_parameter('yield_stop_dist').value)
        x, y, _ = self.paths[pid].at(self.arc[pid])
        d = self.robot_dist(x, y)
        if d >= slow:
            return 1.0
        if d <= stop:
            return 0.0
        return (d - stop) / (slow - stop)


def main(args=None):
    rclpy.init(args=args)
    node = PedestrianController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
