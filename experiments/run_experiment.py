#!/usr/bin/env python3
"""阶段五实验主脚本：遍历参数组合 × 重复，采集 M5/M6/M7 + 定位误差 + RTF。

运行前置：用户已在普通终端启动仿真（餐厅场景 + 行人 + Nav2 栈），本脚本
通过 DDS 连接到现有 ROS 图，完成"改参数 → 重随机化行人 → 复位机器人 →
发导航目标 → 采集指标"的循环。

用法（需 source ROS + 工作空间）：
    python3 experiments/run_experiment.py --discover                 # 打印参数名（调试用）
    python3 experiments/run_experiment.py --combo 0 --repeats 5      # 跑 L9 第 0 组
    python3 experiments/run_experiment.py --all --repeats 5          # 跑全部 L9
"""

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
from geometry_msgs.msg import Pose, Point, Quaternion, PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Empty, String

from params import (
    L9, TASKS, MAP_TO_WORLD_OFFSET, XY_GOAL_TOLERANCE,
    FACTORS, W_OBS_MAP, NAV2_PARAM_NODES, combo_from_row, nav2_param_updates,
)
from metrics import MetricsCollector


def ros2_cli(*args):
    """调用 ros2 命令行，返回 stdout 文本。"""
    try:
        r = subprocess.run(['ros2'] + list(args), capture_output=True, text=True, timeout=30)
        return r.stdout + r.stderr
    except Exception as e:
        return f'<error: {e}>'


class ParamManager:
    """通过 ros2 param CLI 设置/校验 Nav2 参数。"""

    def set_param(self, node, pname, value):
        out = ros2_cli('param', 'set', node, pname, str(value))
        # 校验
        got = ros2_cli('param', 'get', node, pname)
        ok = ('not set' not in got and str(value) in got)
        return ok, out.strip(), got.strip()

    def apply_combo(self, combo):
        """应用一组因子水平到 Nav2。返回 [(node, pname, value, ok)]。"""
        results = []
        for node, pname, value in nav2_param_updates(combo):
            ok, out, got = self.set_param(node, pname, value)
            results.append((node, pname, value, ok))
            if not ok:
                print(f'  [WARN] 参数未生效 {node}/{pname}={value}: set={out!r} get={got!r}')
        return results

    def reseed_pedestrians(self, seed):
        """修改行人 seed → 触发控制器重新随机化相位 + 传送。"""
        return ros2_cli('param', 'set', '/pedestrian_controller', 'seed', str(seed))

    def set_pedestrian_speed(self, v_p):
        """统一行人速度（v_p 因子）。"""
        return ros2_cli('param', 'set', '/pedestrian_controller', 'speed_override', str(v_p))

    def discover(self):
        """打印与实验相关的所有节点参数名，用于核对 NAV2_PARAM_NODES 映射。"""
        nodes = ros2_cli('node', 'list').split()
        print('== 相关节点参数列表 ==')
        for n in nodes:
            if any(k in n for k in ('costmap', 'controller', 'smoother')):
                print(f'\n### {n}')
                plist = ros2_cli('param', 'list', n)
                for line in plist.splitlines():
                    line = line.strip()
                    if line and any(k in line for k in (
                            'inflation_radius', 'cost_scaling_factor',
                            'sim_time', 'BaseObstacle')):
                        print('  ' + line)


class ExperimentRunner(MetricsCollector):
    """导航 + 复位 + 指标采集（继承 MetricsCollector 的订阅与指标计算）。"""

    def __init__(self, pedestrian_ids, use_decision=False):
        super().__init__(pedestrian_ids)
        self.use_decision = use_decision

        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._set_state = self.create_client(SetEntityState, '/set_entity_state')
        self._clear_local = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self._clear_global = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self._initpose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)

        # 决策层模式：目标与状态都走决策层的话题，不再直接占用 navigate_to_pose
        self.dec_status = {}
        if use_decision:
            self._goal_pub = self.create_publisher(PoseStamped, '/decision/goal', 10)
            self._dec_cancel_pub = self.create_publisher(Empty, '/decision/cancel', 10)
            self.create_subscription(String, '/decision/status', self._dec_status_cb, 10)

        self._action_wait = 5.0

    # ------------------------------------------------------------------
    # 复位机器人到任务起点
    # ------------------------------------------------------------------
    def teleport_robot(self, map_x, map_y, yaw=0.0):
        if not self._set_state.service_is_ready():
            self._set_state.wait_for_service(timeout_sec=5.0)
        if not self._set_state.service_is_ready():
            self.get_logger().error('set_entity_state 服务不可用')
            return False
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = 'diff_chassis'
        req.state.pose = Pose(
            position=Point(x=map_x + MAP_TO_WORLD_OFFSET[0],
                           y=map_y + MAP_TO_WORLD_OFFSET[1],
                           z=0.05),
            orientation=Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0)))
        req.state.reference_frame = 'world'
        fut = self._set_state.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        return fut.done() and fut.result() is not None and fut.result().success

    def send_initial_pose(self, map_x, map_y, yaw=0.0):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position = Point(x=map_x, y=map_y, z=0.0)
        msg.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
        # 小协方差：起始位姿已知
        c = 0.05 * 0.05
        cov = [0.0] * 36
        for i in (0, 7, 14, 21, 28, 35):
            cov[i] = c
        msg.pose.covariance = cov
        self._initpose_pub.publish(msg)

    def clear_costmaps(self):
        for cli, name in ((self._clear_local, 'local'), (self._clear_global, 'global')):
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f'{name} costmap clear 服务不可用')

    def reset_robot(self, map_x, map_y, yaw=0.0, settle=2.0):
        if not self.teleport_robot(map_x, map_y, yaw):
            raise RuntimeError('复位失败：/set_entity_state 不可用')
        self.send_initial_pose(map_x, map_y, yaw)
        self.clear_costmaps()
        # 等待 AMCL 收敛 + TF 稳定
        t0 = time.time()
        while time.time() - t0 < settle:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------
    # 导航 + 采集
    # ------------------------------------------------------------------
    def go_to(self, x, y, yaw=0.0, timeout=120.0):
        """发送 NavigateToPose，采集期间记录数据；返回 (status, sim_dur, metrics)。"""
        if not self._client.wait_for_server(timeout_sec=self._action_wait):
            self.get_logger().error('navigate_to_pose action server 不可用')
            return 'SERVER_UNAVAILABLE', 0.0, None

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.reset()
        sim_t0 = self.sim_time
        wall_t0 = self.wall_time

        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        gh = future.result()
        if gh is None or not gh.accepted:
            return 'REJECTED', 0.0, None

        t0 = time.time()
        result_future = gh.get_result_async()
        while not result_future.done():
            self.sample()
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > timeout:
                gh.cancel_goal_async()
                return 'TIMEOUT', time.time() - t0, None

        self.sample()
        sim_t1 = self.sim_time
        wall_t1 = self.wall_time
        sim_dur = (sim_t1 - sim_t0) if (sim_t0 is not None and sim_t1 is not None) else float('nan')
        # 终态状态码取自 result 响应；gh.status 实测可能滞后在 EXECUTING(2)
        resp = result_future.result()
        code = getattr(resp, 'status', None)
        if code is None:
            code = gh.status
        status = 'SUCCEEDED' if code == 4 else f'STATUS_{code}'
        m = self.metrics(sim_t0, sim_t1, wall_t0, wall_t1)
        return status, sim_dur, m

    # ------------------------------------------------------------------
    # 决策层模式：目标交给决策层，读取 /decision/status
    # ------------------------------------------------------------------
    def _dec_status_cb(self, msg):
        try:
            self.dec_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def cancel_decision(self):
        self._dec_cancel_pub.publish(Empty())
        # 等待决策层确认取消（最多 2s）
        t0 = time.time()
        while time.time() - t0 < 2.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.dec_status.get('status') == 'IDLE':
                break

    def go_to_decision(self, x, y, yaw=0.0, timeout=180.0):
        """下发目标给决策层并等待终态。返回 (status, sim_dur, metrics)。"""
        self.cancel_decision()

        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        gid = goal.header.stamp.sec * 10 ** 9 + goal.header.stamp.nanosec
        goal.pose.position = Point(x=x, y=y, z=0.0)
        goal.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))

        self.reset()
        sim_t0 = self.sim_time
        wall_t0 = self.wall_time

        # 连发三帧，避免单帧丢失
        for _ in range(3):
            self._goal_pub.publish(goal)
            rclpy.spin_once(self, timeout_sec=0.05)

        status = 'NO_RESPONSE'
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.sample()
            rclpy.spin_once(self, timeout_sec=0.05)
            st = self.dec_status
            if st.get('goal_id') != gid:
                continue
            if st.get('status') == 'DONE':
                status = 'SUCCEEDED'
                break
            if st.get('status') == 'FAILED':
                status = 'FAILED'
                break
        else:
            status = 'TIMEOUT'
            self.cancel_decision()

        self.sample()
        sim_t1 = self.sim_time
        wall_t1 = self.wall_time
        sim_dur = (sim_t1 - sim_t0) if (sim_t0 is not None and sim_t1 is not None) else float('nan')
        m = self.metrics(sim_t0, sim_t1, wall_t0, wall_t1) or {}
        st = self.dec_status
        m.update({
            'trig_slow': st.get('trig_slow', 0),
            'trig_wait': st.get('trig_wait', 0),
            'trig_bypass': st.get('trig_bypass', 0),
            'trig_escape': st.get('trig_escape', 0),
            'wait_time_s': st.get('wait_time', 0.0),
            'mode_switches': st.get('switches', 0),
        })
        return status, sim_dur, m


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--discover', action='store_true', help='仅打印参数名')
    parser.add_argument('--all', action='store_true', help='跑全部 L9 组合')
    parser.add_argument('--combo', type=int, default=None, help='跑指定 L9 组合下标（0-8）')
    parser.add_argument('--repeats', type=int, default=5)
    parser.add_argument('--task', default='straight_channel')
    parser.add_argument('--seed-base', type=int, default=1000)
    parser.add_argument('--pedestrians', default='1,2,3')
    parser.add_argument('--output', default='results/pilot.csv')
    parser.add_argument('--settle', type=float, default=2.0)
    parser.add_argument('--baseline', action='store_true',
                        help='不套用 L9 因子，使用 nav2_params.yaml 当前参数（pilot 验证）')
    parser.add_argument('--append', action='store_true', help='追加写入已有 CSV')
    parser.add_argument('--decision', action='store_true',
                        help='目标经决策层（/decision/goal）下发，并记录决策计数')
    parser.add_argument('--dec-config', default='',
                        help='决策配置标签（D0-D4），写入 CSV 便于分组')
    parser.add_argument('--timeout', type=float, default=120.0, help='单次导航超时（秒）')
    args = parser.parse_args()

    if args.discover:
        rclpy.init()
        ParamManager().discover()
        return

    task = next((t for t in TASKS if t['id'] == args.task), TASKS[0])
    pids = [int(x) for x in args.pedestrians.split(',') if x.strip()]

    if args.baseline:
        # pilot：不套用因子，直接用 nav2_params.yaml 当前参数
        combos = [-1]
    else:
        combos = list(range(len(L9))) if args.all else ([args.combo] if args.combo is not None else [0])

    rclpy.init()
    runner = ExperimentRunner(pids, use_decision=args.decision)
    pm = ParamManager()

    # 等待首帧数据
    for _ in range(50):
        rclpy.spin_once(runner, timeout_sec=0.1)
        if (runner.amcl is not None and runner.odom is not None
                and runner.gt is not None and runner.sim_time is not None):
            break

    os.makedirs(os.path.dirname(args.output) or '.', exist_ok=True)
    fieldnames = [
        'combo_id', 'v_p', 'r_inf', 'w_obs', 't_fwd',
        'task', 'repeat', 'seed',
        'status', 'success', 'duration_sim_s',
        'min_ped_dist_m', 'collision',
        'min_ped_dist_p1', 'min_ped_dist_p2', 'min_ped_dist_p3',
        'pos_err_mean_m', 'pos_err_max_m',
        'yaw_err_mean_deg', 'yaw_err_max_deg',
        'osc_count', 'rtf',
    ]
    if args.decision:
        fieldnames += ['dec_config', 'trig_slow', 'trig_wait', 'trig_bypass',
                       'trig_escape', 'wait_time_s', 'mode_switches']
    has_header = (args.append and os.path.exists(args.output)
                  and os.path.getsize(args.output) > 0)
    out = open(args.output, 'a' if args.append else 'w', newline='')
    writer = csv.DictWriter(out, fieldnames=fieldnames)
    if not has_header:
        writer.writeheader()

    for cidx in combos:
        if cidx < 0:
            combo = {'v_p': 0.25, 'r_inf': 0.30, 'w_obs': '中', 't_fwd': 2.5}
            print('\n===== baseline（不套用 L9 因子） =====')
        else:
            row = L9[cidx]
            combo = combo_from_row(row)
            print(f'\n===== 组合 {cidx}：v_p={combo["v_p"]} r_inf={combo["r_inf"]} '
                  f'w_obs={combo["w_obs"]} t_fwd={combo["t_fwd"]} =====')
            # 应用可动态修改的参数（膨胀层）；DWB 静态参数由启动文件注入
            pm.apply_combo(combo)
        # 统一行人速度（v_p 因子）
        pm.set_pedestrian_speed(combo['v_p'])

        for r in range(args.repeats):
            seed = args.seed_base + max(cidx, 0) * args.repeats + r
            pm.reseed_pedestrians(seed)
            runner.reset_robot(*task['start'][:2], yaw=task['start'][2], settle=args.settle)

            status, sim_dur, m = (runner.go_to_decision(*task['goal'], timeout=args.timeout)
                                  if args.decision else runner.go_to(*task['goal']))
            m = m or {}
            success = (status == 'SUCCEEDED') and not m.get('collision', False)

            rec = {
                'combo_id': cidx,
                'v_p': combo['v_p'], 'r_inf': combo['r_inf'],
                'w_obs': combo['w_obs'], 't_fwd': combo['t_fwd'],
                'task': task['id'], 'repeat': r, 'seed': seed,
                'status': status, 'success': int(success),
                'duration_sim_s': round(sim_dur, 2) if not math.isnan(sim_dur) else '',
                'min_ped_dist_m': round(m.get('min_ped_dist', float('nan')), 4),
                'collision': int(m.get('collision', False)),
                'min_ped_dist_p1': round(m.get('min_ped_dist_p1', float('nan')), 4),
                'min_ped_dist_p2': round(m.get('min_ped_dist_p2', float('nan')), 4),
                'min_ped_dist_p3': round(m.get('min_ped_dist_p3', float('nan')), 4),
                'pos_err_mean_m': round(m.get('pos_err_mean', 0), 4),
                'pos_err_max_m': round(m.get('pos_err_max', 0), 4),
                'yaw_err_mean_deg': round(m.get('yaw_err_mean_deg', 0), 3),
                'yaw_err_max_deg': round(m.get('yaw_err_max_deg', 0), 3),
                'osc_count': m.get('osc_count', 0),
                'rtf': round(m.get('rtf', float('nan')), 3),
            }
            if args.decision:
                rec.update({
                    'dec_config': args.dec_config,
                    'trig_slow': m.get('trig_slow', 0),
                    'trig_wait': m.get('trig_wait', 0),
                    'trig_bypass': m.get('trig_bypass', 0),
                    'trig_escape': m.get('trig_escape', 0),
                    'wait_time_s': m.get('wait_time_s', 0.0),
                    'mode_switches': m.get('mode_switches', 0),
                })
            writer.writerow(rec)
            out.flush()
            print(f'  repeat {r} seed={seed} -> {status} '
                  f'dur={rec["duration_sim_s"]}s min_dist={rec["min_ped_dist_m"]}m '
                  f'coll={rec["collision"]} succ={success}'
                  + (f' trig={rec["trig_slow"]}/{rec["trig_wait"]}/'
                     f'{rec["trig_bypass"]}/{rec["trig_escape"]}'
                     f' wait={rec["wait_time_s"]}s' if args.decision else ''))
            if os.environ.get('DUMP_TRAJ'):
                import csv as _csv
                path = f'/tmp/traj_{cidx}_{task["id"]}_{r}.csv'
                with open(path, 'w', newline='') as tf:
                    w = _csv.writer(tf)
                    w.writerow(['t', 'amcl_x', 'amcl_y', 'amcl_yaw',
                                'robot_x', 'robot_y', 'robot_yaw', 'wz', 'min_dist'])
                    w.writerows(runner.samples)
                print(f'    轨迹已写入 {path}')

    out.close()
    print(f'\n已写入 {args.output}')
    runner.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
