#!/usr/bin/env python3
"""阶段六：行为决策层（Python 监督节点）。

定位
----
DWB 与 TTC critic 只对"当前瞬间"的候选轨迹打分，回答不了"要不要先停下等
行人过去、该往哪一侧绕、卡住了要不要退一步"这类行为级问题。本节点在秒级
尺度上做行为选择，是 Nav2 之上的一层"决策—执行"结构：

    实验驱动 --/decision/goal--> 决策层 --NavigateToPose--> Nav2 规划/控制
                                |--velocity_smoother 动态限速--> 速度闸门
                                |--清除代价地图 + /backup--> 脱困

四类决策（可用参数逐档开关，用于阶梯式消融实验）
    SLOW     减速：限速降到 v_slow（默认 0.12 m/s），保持通行
    WAIT     停等：限速置零，原地等待冲突解除
    SIDESTEP 绕行：向空闲一侧偏 d_side（默认 0.45 m）下发临时目标，
                   到达后自动恢复原目标
    ESCAPE   脱困：长时间无位移 → 清代价地图 + 倒退 d_backup 后恢复原目标

感知：不依赖 Gazebo 真值。对 /scan 做欧式聚类 + 最小二乘圆拟合（行人圆柱
r=0.22 m），只有"半径拟合在 0.14–0.34 m 且拟合残差小"的簇才认定为行人，
桌面/墙体等平面结构因拟合半径发散被剔除。

风险度量：
    clearance = 机器人足印中心到行人中心的水平距离 − 行人半径 − 车体半宽
    closing   = −d(clearance)/dt（EMA 平滑）
    TTC       = clearance / closing
只有横向偏移 |y| < 0.45 m（行人半径 + 车体半宽）的"占道"行人才参与决策，
侧面擦过不触发，避免把礼让变成无谓停车。

接口（与实验驱动解耦，驱动只当它是"另一个导航服务"）：
    订阅 /decision/goal    (geometry_msgs/PoseStamped, frame=map)  新任务目标
    订阅 /decision/cancel  (std_msgs/Empty)                        取消当前任务
    发布 /decision/status  (std_msgs/String, JSON, 10 Hz)          状态 + 决策计数
"""

import json
import math
import traceback

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Quaternion
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter as ParameterMsg
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from nav2_msgs.action import BackUp, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap

try:
    import tf2_ros
except ImportError:  # pragma: no cover - tf2 缺失时退化为"传感器与车体同心"
    tf2_ros = None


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


def circle_fit(pts):
    """Kasa 最小二乘圆拟合。返回 (cx, cy, r, rms) 或 None。

    行人圆柱在激光里是一段圆弧，拟合半径应≈0.22 m；墙面/桌面是直线，
    拟合半径会发散（数百米）或残差很大，据此区分行人与静态家具。
    """
    n = len(pts)
    if n < 5:
        return None
    sx = sy = sxx = syy = sxy = sxz = syz = sz = 0.0
    for x, y in pts:
        z = x * x + y * y
        sx += x
        sy += y
        sxx += x * x
        syy += y * y
        sxy += x * y
        sxz += x * z
        syz += y * z
        sz += z
    # 法方程：A·[D,E,F]^T = b（z + D x + E y + F = 0）
    a11, a12, a13 = sxx, sxy, sx
    a22, a23 = syy, sy
    a33 = float(n)
    b1, b2, b3 = -sxz, -syz, -sz
    det = (a11 * (a22 * a33 - a23 * a23)
           - a12 * (a12 * a33 - a23 * a13)
           + a13 * (a12 * a23 - a22 * a13))
    if abs(det) < 1e-9:
        return None
    d = (b1 * (a22 * a33 - a23 * a23)
         - a12 * (b2 * a33 - a23 * b3)
         + a13 * (b2 * a23 - a22 * b3)) / det
    e = (a11 * (b2 * a33 - a23 * b3)
         - b1 * (a12 * a33 - a23 * a13)
         + a13 * (a12 * b3 - b2 * a13)) / det
    f = (a11 * (a22 * b3 - b2 * a23)
         - a12 * (a12 * b3 - b2 * a13)
         + b1 * (a12 * a23 - a22 * a13)) / det
    cx = -d / 2.0
    cy = -e / 2.0
    r2 = cx * cx + cy * cy - f
    if r2 <= 0.0:
        return None
    r = math.sqrt(r2)
    err = 0.0
    for x, y in pts:
        err += (math.hypot(x - cx, y - cy) - r) ** 2
    return cx, cy, r, math.sqrt(err / n)


class DecisionSupervisor(Node):
    """四档行为决策：减速 / 停等 / 绕行 / 脱困。"""

    def __init__(self):
        super().__init__('decision_supervisor')

        # ---------------- 可配置参数（全部支持运行时修改） ----------------
        p = self.declare_parameter
        p('enable_slow', True)
        p('enable_wait', True)
        p('enable_bypass', True)
        p('enable_escape', True)
        # E1：预测式停等恢复（关闭时退化为瞬时净距 + 30% 迟滞，即 D2 行为）
        p('enable_predict', False)
        p('resume_horizon', 1.2)  # s，恢复前向外推的预测窗口
        p('resume_clear', 0.60)   # m，预测窗口内要求的最小净距
        p('predict_cap', 5.00)    # m，外推可加的门限上限（E1′ 设为 0.25 以限幅）
        p('predict_once', False)  # 每个冲突片段只允许预测否决一次（E1′ 打开）
        p('t_resume_lock', 0.0)   # s，放行后禁止再次停等的锁定时长（E1′ 设为 1.5）
        # E4：预测触发式侧向让行（先靠边、待行人通过后恢复原目标）
        p('enable_yield', False)
        p('yield_ttc', 4.0)       # s，预测冲突时间小于此值即触发靠边让行
        p('yield_lane', 0.30)     # m，仅"正对车道"的行人触发让行（横穿者不绕不急停）
        p('d_yield_clear', 0.30)  # m，让行后要求与行人间距（M6 指标），由此解析出侧移量
        p('d_yield_fwd', 0.30)    # m，让行目标纵向前推（小：只靠边、不超车）
        p('yield_clear', 1.00)    # m，行人间距回升到该值才结束让行（备用判据）
        p('t_yield_hold', 10.0)   # s，单次让行驻留上限
        # 风险阈值
        p('d_slow', 1.00)        # m，clearance 小于此值 → 减速
        p('d_wait', 0.55)        # m，clearance 小于此值 → 停等
        p('ttc_wait', 1.50)      # s，TTC 小于此值 → 停等
        p('v_slow', 0.12)        # m/s，减速档限速
        p('v_cruise', 0.30)      # m/s，正常限速（与 nav2_params 一致）
        # 绕行
        p('w_free_min', 0.50)    # m，单侧可用横向余量下限（已扣车体半宽）
        p('d_side', 0.45)        # m，绕行横向偏置
        p('t_bypass', 1.0)       # s，冲突持续多久后允许绕行
        p('bypass_cooldown', 6.0)
        p('bypass_max', 3)       # 单次任务绕行次数上限
        p('bypass_max_peds', 1)  # 仅当占道行人不多于该数才绕行（密集横穿应停等而非绕行）
        p('t_side_max', 8.0)     # s，单次绕行导航时长上限，超时取消并恢复原目标
        # 脱困
        p('t_escape', 6.0)       # s，无位移超过该时长判定"卡住"
        p('d_progress', 0.50)    # m，位移超过该值视为有进展
        p('d_backup', 0.30)      # m，脱困倒退距离
        p('v_backup', 0.10)      # m/s，脱困倒退速度
        # 感知
        p('ped_radius_min', 0.14)
        p('ped_radius_max', 0.34)
        p('ped_fit_rms_max', 0.035)
        p('ped_min_points', 5)
        p('scan_max_range', 3.5)
        p('cluster_gap', 0.10)   # m，聚类相邻点距离阈值
        p('corridor_half', 0.45)  # m，占道判据（行人半径 + 车体半宽）
        p('robot_half_width', 0.2339)
        p('ped_radius', 0.22)
        # 状态机
        p('goal_tol', 0.30)      # m，到达判定（仅用于状态上报）
        p('min_dwell', 0.5)      # s，最小驻留
        p('confirm_frames', 3)   # 连续帧确认
        p('t_wait_max', 6.0)     # s，单次停等上限（避免进度检查器判超时）
        p('stuck_guard', 8.0)    # s，无 0.5 m 进展的硬上限
        p('debug_log', False)    # 调试：1 Hz 打印感知结果

        self.enable_slow = bool(self.get_parameter('enable_slow').value)
        self.enable_wait = bool(self.get_parameter('enable_wait').value)
        self.enable_bypass = bool(self.get_parameter('enable_bypass').value)
        self.enable_escape = bool(self.get_parameter('enable_escape').value)
        self.enable_predict = bool(self.get_parameter('enable_predict').value)
        self.enable_yield = bool(self.get_parameter('enable_yield').value)

        # ---------------- 状态 ----------------
        self.mode = 'CRUISE'
        self.nav_state = 'IDLE'      # IDLE/SENDING/RUNNING/CANCELING/CANCELED/DONE/FAILED
        self.nav_kind = ''           # FINAL / SIDE / BACKUP
        self.pending = ''            # SIDE / RESUME / BACKUP
        self.task_status = 'IDLE'    # IDLE / RUNNING / DONE / FAILED
        self.final = None            # (x, y, yaw) map
        self.goal_id = 0
        self.task_t0 = None
        self.cap = None

        # 计数（每次任务复位）
        self.trig = {'slow': 0, 'wait': 0, 'bypass': 0, 'escape': 0}
        self.wait_time = 0.0
        self.switches = 0
        self.bypass_used = 0
        self.last_bypass_t = None

        # 感知
        self.scan = None
        self.scan_t = None
        self.amcl = None
        self.odom = None
        self.tf_buffer = None
        if tf2_ros is not None:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.clear_min = float('inf')
        self.closing = 0.0
        self.ttc = float('inf')
        self.free_left = 1.2
        self.free_right = 1.2
        self.ped = None              # 最近占道行人 (x, y, r, clearance) base 系
        self._prev_clear = None
        self._prev_ped_map = None    # 上一帧同一行人的 map 位置（用于身份连续性检查）
        self._prev_ped_absy = 0.0
        self.lat_rate = 0.0          # 横向接近速率（>0 表示行人正在切入本车路径）
        self.crossing = False
        self._pred_used = False      # 本冲突片段内预测是否已行使过一次否决权
        self._resume_lock_t = None   # 上一次停等放行的时刻（用于放行后锁定）
        self._side_yield = False     # 当前侧向目标是"让行靠边"而非"绕行通过"
        self._yield_hold = False     # 让行到位后的驻留状态
        self._yield_hold_t0 = None

        # 卡住检测
        self._anchor = None
        self._anchor_t = None
        self._conflict_t0 = None
        self._cand = ''
        self._cand_n = 0
        self._mode_t0 = self.get_clock().now()
        self._last_tick = self.get_clock().now()
        self._last_debug = self.get_clock().now()
        self._last_scan_warn = 0.0
        self._nav_timeout_t = None
        self._side_t0 = None
        self.n_clusters = 0
        self.n_peds = 0
        self.nearest_any = None

        # ---------------- 接口 ----------------
        self.create_subscription(LaserScan, 'scan', self._scan_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._amcl_cb, 10)
        self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.create_subscription(PoseStamped, '/decision/goal', self._goal_cb, 10)
        self.create_subscription(Empty, '/decision/cancel', self._cancel_cb, 10)
        self.status_pub = self.create_publisher(String, '/decision/status', 10)

        self.nav_cli = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.backup_cli = ActionClient(self, BackUp, 'backup')
        self.clear_local = self.create_client(
            ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.clear_global = self.create_client(
            ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.vs_param = self.create_client(
            SetParameters, '/velocity_smoother/set_parameters')

        self.add_on_set_parameters_callback(self._on_param)
        rate = 10.0
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            '决策层已启动：slow=%s wait=%s bypass=%s escape=%s predict=%s'
            % (self.enable_slow, self.enable_wait, self.enable_bypass,
               self.enable_escape, self.enable_predict))

    # ==================================================================
    # 参数回调
    # ==================================================================
    def _on_param(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'enable_slow':
                self.enable_slow = bool(prm.value)
            elif prm.name == 'enable_wait':
                self.enable_wait = bool(prm.value)
            elif prm.name == 'enable_bypass':
                self.enable_bypass = bool(prm.value)
            elif prm.name == 'enable_escape':
                self.enable_escape = bool(prm.value)
            elif prm.name == 'enable_predict':
                self.enable_predict = bool(prm.value)
            elif prm.name == 'enable_yield':
                self.enable_yield = bool(prm.value)
        self.get_logger().info(
            '决策配置更新：slow=%s wait=%s bypass=%s escape=%s predict=%s'
            % (self.enable_slow, self.enable_wait, self.enable_bypass,
               self.enable_escape, self.enable_predict))
        return SetParametersResult(successful=True)

    # ==================================================================
    # 数据回调
    # ==================================================================
    def _scan_cb(self, msg):
        self.scan = msg
        self.scan_t = self.get_clock().now()

    def _amcl_cb(self, msg):
        q = msg.pose.pose.orientation
        self.amcl = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     quat_to_yaw(q.x, q.y, q.z, q.w))

    def _odom_cb(self, msg):
        q = msg.pose.pose.orientation
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     quat_to_yaw(q.x, q.y, q.z, q.w))

    def _goal_cb(self, msg):
        stamp = msg.header.stamp
        gid = stamp.sec * 10 ** 9 + stamp.nanosec
        if gid == self.goal_id and self.task_status == 'RUNNING':
            return  # 驱动连发多帧，同一目标只处理一次
        q = msg.pose.orientation
        self.final = (msg.pose.position.x, msg.pose.position.y, quat_to_yaw(q.x, q.y, q.z, q.w))
        self.goal_id = gid
        self.task_status = 'RUNNING'
        self.task_t0 = self.get_clock().now()
        self.trig = {'slow': 0, 'wait': 0, 'bypass': 0, 'escape': 0}
        self.wait_time = 0.0
        self.switches = 0
        self.bypass_used = 0
        self.last_bypass_t = None
        self._side_yield = False
        self._yield_hold = False
        self._yield_hold_t0 = None
        self._pred_used = False
        self._anchor = None
        self._anchor_t = None
        self._conflict_t0 = None
        self._set_mode('CRUISE', now=self.get_clock().now(), force=True)
        self._set_cap(float(self.get_parameter('v_cruise').value))
        if self.nav_state in ('RUNNING', 'SENDING', 'CANCELING'):
            self.pending = 'RESUME'
            self._nav_cancel()
        else:
            self.nav_state = 'IDLE'
            self.pending = 'RESUME'
        self.get_logger().info('收到新目标 id=%d (%.2f, %.2f)'
                               % (gid, self.final[0], self.final[1]))

    def _cancel_cb(self, msg):
        self.get_logger().info('收到取消请求')
        self.pending = ''
        self.task_status = 'IDLE'
        self._nav_cancel()
        self._set_mode('CRUISE', now=self.get_clock().now(), force=True)
        self._set_cap(float(self.get_parameter('v_cruise').value))

    # ==================================================================
    # 速度闸门：直接改 velocity_smoother 的限幅（运行时验证有效）
    # ==================================================================
    def _set_cap(self, v):
        v = max(0.0, float(v))
        w = 1.5 if v > 0.2 else (1.0 if v > 0.0 else 0.0)
        if self.cap is not None and abs(self.cap[0] - v) < 1e-6 and abs(self.cap[1] - w) < 1e-6:
            return
        self.cap = (v, w)
        if not self.vs_param.service_is_ready():
            self.vs_param.wait_for_service(timeout_sec=0.1)
            if not self.vs_param.service_is_ready():
                self.get_logger().warn('velocity_smoother 参数服务不可用，限速未生效')
                return
        req = SetParameters.Request()
        max_p = ParameterMsg()
        max_p.name = 'max_velocity'
        max_p.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[v, 0.0, w])
        min_p = ParameterMsg()
        min_p.name = 'min_velocity'
        min_p.value = ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY, double_array_value=[-v, 0.0, -w])
        req.parameters = [max_p, min_p]
        self.vs_param.call_async(req)

    # ==================================================================
    # 感知：聚类 + 圆拟合识别行人
    # ==================================================================
    def _scan_points_base(self, scan):
        """激光点变换到 base_footprint 系（仅平面变换）。"""
        p = self.get_parameter
        rmax = float(p('scan_max_range').value)
        rmin = max(scan.range_min, 0.10)
        dx = dy = dyaw = 0.0
        if self.tf_buffer is not None and scan.header.frame_id:
            try:
                tr = self.tf_buffer.lookup_transform(
                    'base_footprint', scan.header.frame_id, Time(),
                    timeout=Duration(seconds=0.05))
                t = tr.transform.translation
                q = tr.transform.rotation
                dx, dy = t.x, t.y
                dyaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            except Exception:
                dx = dy = dyaw = 0.0
        c, s = math.cos(dyaw), math.sin(dyaw)
        pts = []
        a = scan.angle_min
        inc = scan.angle_increment
        for i, r in enumerate(scan.ranges):
            angle = a + i * inc
            if not math.isfinite(r) or r < rmin or r > rmax:
                pts.append(None)
                continue
            lx, ly = r * math.cos(angle), r * math.sin(angle)
            pts.append((dx + c * lx - s * ly, dy + s * lx + c * ly))
        return pts

    def _clusters(self, pts, gap):
        out, cur, prev = [], [], None
        for pt in pts:
            if pt is None:
                if cur:
                    out.append(cur)
                cur, prev = [], None
                continue
            if prev is not None:
                if math.hypot(pt[0] - prev[0], pt[1] - prev[1]) > gap:
                    out.append(cur)
                    cur = []
            cur.append(pt)
            prev = pt
        if cur:
            out.append(cur)
        return out

    def _evaluate(self, now):
        """更新 self.ped / clearance / closing / ttc / free_left / free_right。"""
        self.ped = None
        self.clear_min = float('inf')
        self.ttc = float('inf')
        self.free_left = 1.2
        self.free_right = 1.2
        if self.scan is None or self.scan_t is None:
            return
        if (now - self.scan_t).nanoseconds * 1e-9 > 0.6:
            return
        p = self.get_parameter
        pts = self._scan_points_base(self.scan)
        clusters = self._clusters(pts, float(p('cluster_gap').value))
        rmin = float(p('ped_radius_min').value)
        rmax = float(p('ped_radius_max').value)
        rms_max = float(p('ped_fit_rms_max').value)
        nmin = int(p('ped_min_points').value)
        r_ped = float(p('ped_radius').value)
        half_w = float(p('robot_half_width').value)
        corridor = float(p('corridor_half').value)

        peds = []
        for cl in clusters:
            if len(cl) < nmin:
                continue
            fit = circle_fit(cl)
            if fit is None:
                continue
            cx, cy, r, rms = fit
            if not (rmin <= r <= rmax) or rms > rms_max:
                continue
            d_center = math.hypot(cx, cy)
            if d_center > float(p('scan_max_range').value) or d_center < 0.25:
                continue
            clearance = d_center - r_ped - half_w
            peds.append({'x': cx, 'y': cy, 'r': r, 'clearance': clearance,
                         'in_corridor': abs(cy) < corridor})

        self.n_clusters = len(clusters)
        self.n_peds = len(peds)
        self.nearest_any = min(peds, key=lambda q: abs(q['y'])) if peds else None

        # 最近占道行人
        cands = [q for q in peds if q['in_corridor']]
        if cands:
            self.ped = min(cands, key=lambda q: q['clearance'])
            self.clear_min = max(0.0, self.ped['clearance'])

        # 横向接近速率：判断来人是"横穿"（|y| 变小）还是"对向"（|y| 基本不变）
        dt_lat = max(1e-3, (now - self._last_tick).nanoseconds * 1e-9)
        if self.ped is not None and self.amcl is not None:
            c, s = math.cos(self.amcl[2]), math.sin(self.amcl[2])
            mx = self.amcl[0] + c * self.ped['x'] - s * self.ped['y']
            my = self.amcl[1] + s * self.ped['x'] + c * self.ped['y']
            same = (self._prev_ped_map is not None
                    and math.hypot(mx - self._prev_ped_map[0], my - self._prev_ped_map[1]) < 0.45)
            if same:
                raw_lat = (self._prev_ped_absy - abs(self.ped['y'])) / dt_lat
                raw_lat = max(-0.5, min(0.5, raw_lat))
                self.lat_rate = 0.7 * self.lat_rate + 0.3 * raw_lat
            else:
                self.lat_rate = 0.0
            self._prev_ped_map = (mx, my)
            self._prev_ped_absy = abs(self.ped['y'])
        else:
            self._prev_ped_map = None
            self.lat_rate = 0.0
        self.crossing = self.lat_rate > 0.05

        # 接近速率（EMA）：对"最小间距"做差分，同时反映双方运动
        if self._prev_clear is None:
            self._prev_clear = self.clear_min
        cl_now = self.clear_min if self.clear_min < 1e5 else 2.0
        cl_prev = self._prev_clear if self._prev_clear < 1e5 else 2.0
        dt = max(1e-3, (now - self._last_tick).nanoseconds * 1e-9)
        raw = (cl_prev - cl_now) / dt
        raw = max(0.0, min(1.5, raw))
        self.closing = 0.7 * self.closing + 0.3 * raw
        self._prev_clear = self.clear_min
        if self.closing > 0.03 and self.clear_min < 1e5:
            self.ttc = self.clear_min / self.closing

        # 侧向可用余量：取非"目标行人"点簇的激光点，左右各自最近横向距离
        tgt = self.ped
        left = right = 1.2
        for cl in clusters:
            if tgt is not None and len(cl) >= nmin:
                fit = circle_fit(cl)
                if fit is not None and math.hypot(fit[0] - tgt['x'], fit[1] - tgt['y']) < 0.1:
                    continue
            for x, y in cl:
                if x < 0.15 or x > 1.6:
                    continue
                if y > 0.02:
                    left = min(left, y)
                elif y < -0.02:
                    right = min(right, -y)
        self.free_left = max(0.0, left - half_w)
        self.free_right = max(0.0, right - half_w)

    # ==================================================================
    # 决策
    # ==================================================================
    def _desired_mode(self, now):
        p = self.get_parameter
        d_slow = float(p('d_slow').value)
        d_wait = float(p('d_wait').value)
        ttc_wait = float(p('ttc_wait').value)

        if self.nav_kind == 'SIDE' and self.nav_state == 'RUNNING':
            return 'YIELD' if self._side_yield else 'SIDESTEP'

        # E4 驻留：让行到位后原地等行人"走过去"，而不是等间距回升——
        # 对向行人是匀速直行，靠边后间距只会在 0.5–0.7 m 徘徊，若按间距回升
        # 放行会立刻再次触发让行（实测单次任务让行 5 次、任务超时）。
        if self._yield_hold:
            held = (now - self._yield_hold_t0).nanoseconds * 1e-9
            ahead = self.ped is not None and self.ped['x'] > 0.25
            if ahead and held < float(p('t_yield_hold').value):
                return 'WAIT'
            self._yield_hold = False
            if self.nav_state == 'IDLE' and self.pending == '' and self.final is not None:
                self.pending = 'RESUME'

        conflict = self.ped is not None
        if conflict:
            if self._conflict_t0 is None:
                self._conflict_t0 = now
        else:
            self._conflict_t0 = None
            self._pred_used = False

        # 停等只对"横穿"安全：对向行人不会避让，停在原地等于等它撞上来，
        # 因此对向冲突只降速 + 绕行，不做长时间停等。
        hard = conflict and (self.clear_min < d_wait
                             or (self.ttc < ttc_wait and self.crossing))
        soft = conflict and self.clear_min < d_slow

        # 迟滞：退出阈值放宽 30%
        if self.mode == 'WAIT':
            if self.enable_predict and conflict and not (
                    bool(p('predict_once').value) and self._pred_used):
                # E1 预测式恢复：停等解除不能只看"当前"净距。行人正在接近
                # （closing > 0）时，当前 0.6 m 可能 1 s 后只剩 0.3 m；因此用
                # 外推窗口内的最小净距作判据，只有未来 resume_horizon 内都
                # 不会跌破 resume_clear 才放行（D2 只看瞬时值，会提前起步）。
                # E1′ 增加限幅/一次性/放行锁定：E1 原版门限无上限且一直生效，
                # 会与 t_wait_max 强制放行相撞，产生停等—减速抖动（切换 26 次）。
                horizon = float(p('resume_horizon').value)
                ext = min(max(0.0, self.closing) * horizon,
                          float(p('predict_cap').value))
                gate = min(self.clear_min, self.clear_min + ext)
                need = max(d_wait * 1.3, float(p('resume_clear').value))
                hard = gate < need or (self.ttc < ttc_wait * 1.3 and self.crossing)
                soft = gate < max(d_slow * 1.3, need)
                if gate < need and self.clear_min >= d_wait:
                    self._pred_used = True   # 预测否决了一个本可放行的时刻
            else:
                hard = conflict and (self.clear_min < d_wait * 1.3
                                     or (self.ttc < ttc_wait * 1.3 and self.crossing))
                soft = conflict and self.clear_min < d_slow * 1.3
        elif self.mode == 'SLOW':
            soft = conflict and self.clear_min < d_slow * 1.3

        if hard and self.enable_wait and not self._lock_active(now):
            desired = 'WAIT'
        elif hard and self.enable_slow:
            desired = 'SLOW'
        elif soft and self.enable_slow:
            desired = 'SLOW'
        else:
            desired = 'CRUISE'

        # 停等超时保护：停太久反而会触发 Nav2 进度检查器判定失败
        if self.mode == 'WAIT':
            wh = (now - self._mode_t0).nanoseconds * 1e-9
            if wh > float(p('t_wait_max').value):
                desired = 'SLOW'

        # 绕行：冲突持续 t_bypass 且单侧余量足够 → 侧向偏置
        # 仅限"对向/静止"目标：横穿冲突时侧向偏置等于把自己提前送进对方的
        # 行进路径，只会缩小间距；此时正确动作是停等。密集横穿（多人同时
        # 占道）同样禁止绕行。消融实验 D3/D4 早期失效（0/5、失败率飙升）即
        # 源于在横穿走廊里反复侧移。
        if (self.enable_bypass and desired in ('WAIT', 'SLOW') and self.nav_kind == 'FINAL'
                and not self.crossing
                and self.n_peds <= int(p('bypass_max_peds').value)):
            held = 0.0 if self._conflict_t0 is None else \
                (now - self._conflict_t0).nanoseconds * 1e-9
            side, side_free = self._side_choice()
            now_s = now.nanoseconds * 1e-9
            cooldown = 1e9 if self.last_bypass_t is None else now_s - self.last_bypass_t
            far = self._dist_to_final() > 1.2
            if (held >= float(p('t_bypass').value)
                    and side_free >= float(p('w_free_min').value)
                    and self.bypass_used < int(p('bypass_max').value)
                    and cooldown >= float(p('bypass_cooldown').value)
                    and far):
                desired = 'SIDESTEP'

        # E4：预测触发式侧向让行。与 D3 绕行的区别有两点：
        #   ① 触发用预测冲突时间 TTC（提前介入），而不是"已经贴脸"的距离阈值；
        #   ② 侧向目标只前推 0.30 m（靠边而不是超车），到位后驻留等行人通过。
        # 这解决了"停等在原地等于等对方撞上来、绕行通过又会贴身"的对向冲突。
        if (self.enable_yield and self.nav_kind == 'FINAL'
                and desired in ('WAIT', 'SLOW')
                and not self.crossing and self.n_peds <= 1
                and self.ped is not None
                and self.ped['x'] > 0.7
                and self.ttc < float(p('yield_ttc').value)
                and self.bypass_used < int(p('bypass_max').value)
                and self._dist_to_final() > 1.0):
            side, side_free = self._side_choice()
            now_s = now.nanoseconds * 1e-9
            cooldown = 1e9 if self.last_bypass_t is None else now_s - self.last_bypass_t
            if (side_free >= float(p('w_free_min').value)
                    and cooldown >= float(p('bypass_cooldown').value)):
                desired = 'YIELD'

        # 脱困：有指令但不前进。仅在"无近距离行人"时倒退：
        # 行人正横穿时倒退既帮不上忙，又可能撞上后方来人，应优先停等。
        if self.enable_escape and self.nav_kind == 'FINAL' \
                and desired in ('CRUISE', 'SLOW') and self._stuck(now) \
                and (self.ped is None or self.clear_min >= float(p('d_slow').value)):
            desired = 'ESCAPE'

        return desired

    def _lock_active(self, now):
        """E1′：停等放行后的一小段锁定期内不允许再次停等，避免"停—走—停"。"""
        if self._resume_lock_t is None:
            return False
        lim = float(self.get_parameter('t_resume_lock').value)
        return (now.nanoseconds * 1e-9 - self._resume_lock_t) < lim

    def _set_mode(self, new, now, force=False):
        if new == self.mode:
            self._cand = ''
            self._cand_n = 0
            return
        if not force:
            if self._cand != new:
                self._cand = new
                self._cand_n = 1
                return
            self._cand_n += 1
            if self._cand_n < int(self.get_parameter('confirm_frames').value):
                return
            dwell = (now - self._mode_t0).nanoseconds * 1e-9
            if dwell < float(self.get_parameter('min_dwell').value):
                return
        old = self.mode
        self.mode = new
        if old == 'WAIT' and new != 'WAIT' and self.enable_predict:
            self._resume_lock_t = now.nanoseconds * 1e-9
        self._cand = ''
        self._cand_n = 0
        self._mode_t0 = now
        self.switches += 1
        key = {'SLOW': 'slow', 'WAIT': 'wait', 'SIDESTEP': 'bypass',
               'YIELD': 'bypass', 'ESCAPE': 'escape'}.get(new)
        if key:
            self.trig[key] += 1
        if new == 'SIDESTEP':
            self.bypass_used += 1
            self.last_bypass_t = now.nanoseconds * 1e-9
        p = self.get_parameter
        if new == 'CRUISE':
            self._set_cap(float(p('v_cruise').value))
        elif new == 'SLOW':
            self._set_cap(float(p('v_slow').value))
        elif new in ('SIDESTEP', 'ESCAPE', 'YIELD'):
            self._set_cap(float(p('v_slow').value))
        elif new == 'WAIT':
            self._set_cap(0.0)
        self.get_logger().info(
            'MODE %s -> %s (clear=%.2f ttc=%.2f free=L%.2f/R%.2f)'
            % (old, new, self.clear_min, self.ttc, self.free_left, self.free_right))

    def _stuck(self, now):
        if self.odom is None:
            return False
        if self._anchor is None:
            self._anchor = self.odom
            self._anchor_t = now
            return False
        p = self.get_parameter
        moved = math.hypot(self.odom[0] - self._anchor[0], self.odom[1] - self._anchor[1])
        if moved > float(p('d_progress').value):
            self._anchor = self.odom
            self._anchor_t = now
            return False
        idle = (now - self._anchor_t).nanoseconds * 1e-9
        return idle > float(p('t_escape').value)

    def _dist_to_final(self):
        if self.amcl is None or self.final is None:
            return 0.0
        return math.hypot(self.final[0] - self.amcl[0], self.final[1] - self.amcl[1])

    # ==================================================================
    # 执行：目标下发 / 取消 / 恢复
    # ==================================================================
    def _nav_start(self, x, y, yaw, kind):
        if not self.nav_cli.server_is_ready() and not self.nav_cli.wait_for_server(timeout_sec=0.05):
            self.get_logger().warn('navigate_to_pose 不可用，稍后重试')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position = Point(x=float(x), y=float(y), z=0.0)
        goal.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
        self.nav_kind = kind
        self.nav_state = 'SENDING'
        self._side_t0 = self.get_clock().now() if kind == 'SIDE' else None
        fut = self.nav_cli.send_goal_async(goal)
        fut.add_done_callback(self._on_accept)
        self.get_logger().info('下发%s目标 (%.2f, %.2f)'
                               % ({'FINAL': '最终', 'SIDE': '绕行', 'BACKUP': '脱困'}.get(kind, kind),
                                  x, y))

    def _on_accept(self, fut):
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.get_logger().warn('导航目标被拒绝')
            self.nav_state = 'FAILED'
            return
        self._nav_gh = gh
        self.nav_state = 'RUNNING'
        rf = gh.get_result_async()
        rf.add_done_callback(self._on_result)

    def _on_result(self, fut):
        resp = fut.result()
        code = getattr(resp, 'status', None)
        if self.nav_state == 'CANCELING':
            self.nav_state = 'CANCELED'
        else:
            self.nav_state = 'DONE' if code == 4 else 'FAILED'
        self.get_logger().info('导航结束 kind=%s state=%s code=%s'
                               % (self.nav_kind, self.nav_state, code))

    def _nav_cancel(self):
        if self.nav_state == 'RUNNING' and getattr(self, '_nav_gh', None) is not None:
            self.nav_state = 'CANCELING'
            self._nav_gh.cancel_goal_async()

    def _side_choice(self):
        """选择绕行侧：让开行人所在的一侧；行人正对时选空间较大的一侧。

        返回 (side, 该侧可用横向余量)，side=+1 为车体左侧。
        """
        if self.ped is not None and abs(self.ped['y']) > 0.05:
            side = -1.0 if self.ped['y'] > 0 else 1.0
        elif self.free_left >= self.free_right:
            side = 1.0
        else:
            side = -1.0
        return side, (self.free_left if side > 0 else self.free_right)

    def _side_point(self):
        if self.amcl is None or self.final is None:
            return None
        ax, ay = self.amcl[0], self.amcl[1]
        dx, dy = self.final[0] - ax, self.final[1] - ay
        n = math.hypot(dx, dy)
        if n < 0.3:
            return None
        ux, uy = dx / n, dy / n
        nx, ny = -uy, ux
        side, side_free = self._side_choice()
        if self.mode == 'YIELD' or self._side_yield:
            # 侧移量按"目标间距"解析求解：让行后要求足印—行人间距 ≥ d_yield_clear，
            # 故侧移 = 目标间距 + 行人半径 + 车体半宽；再受该侧可用余量约束。
            need = (float(self.get_parameter('d_yield_clear').value)
                    + float(self.get_parameter('ped_radius').value)
                    + float(self.get_parameter('robot_half_width').value))
            off = min(need, max(0.15, side_free - 0.10))
            fwd = float(self.get_parameter('d_yield_fwd').value)
        else:
            off = min(float(self.get_parameter('d_side').value), max(0.15, side_free - 0.10))
            fwd = 1.20
        tx = ax + ux * fwd + side * nx * off
        ty = ay + uy * fwd + side * ny * off
        return tx, ty, math.atan2(uy, ux)

    def _start_backup(self):
        if not self.backup_cli.server_is_ready():
            self.backup_cli.wait_for_server(timeout_sec=0.1)
        self.clear_costmaps()
        if not self.backup_cli.server_is_ready():
            self.get_logger().warn('backup action 不可用，跳过脱困')
            self.nav_state = 'IDLE'
            self.pending = 'RESUME'
            return
        goal = BackUp.Goal()
        goal.target.x = float(self.get_parameter('d_backup').value)
        goal.speed = float(self.get_parameter('v_backup').value)
        goal.time_allowance = Duration(seconds=10.0).to_msg()
        self.nav_kind = 'BACKUP'
        self.nav_state = 'SENDING'
        self.backup_cli.send_goal_async(goal).add_done_callback(self._on_backup_accept)
        self.get_logger().info('脱困：清代价地图 + 倒退 %.2f m'
                               % self.get_parameter('d_backup').value)

    def _on_backup_accept(self, fut):
        gh = fut.result()
        if gh is None or not gh.accepted:
            self.nav_state = 'IDLE'
            self.pending = 'RESUME'
            return
        self.nav_state = 'RUNNING'
        gh.get_result_async().add_done_callback(self._on_backup_result)

    def _on_backup_result(self, fut):
        self.nav_state = 'DONE'
        self.get_logger().info('脱困结束，恢复原目标')

    def clear_costmaps(self):
        for cli in (self.clear_local, self.clear_global):
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())

    def _drive(self, now):
        """按导航状态推进：取消 → 换目标 → 到达 → 恢复。"""
        # 看门狗：SENDING/CANCELING 卡住时强制收敛，否则下一个任务无法启动
        if self.nav_state in ('SENDING', 'CANCELING'):
            if self._nav_timeout_t is None:
                self._nav_timeout_t = now.nanoseconds * 1e-9
            elif now.nanoseconds * 1e-9 - self._nav_timeout_t > 5.0:
                self.get_logger().warn('导航状态 %s 超时，强制重置' % self.nav_state)
                self.nav_state = 'CANCELED' if self.nav_state == 'CANCELING' else 'FAILED'
                self._nav_timeout_t = None
        else:
            self._nav_timeout_t = None

        # 绕行导航超时：绕行目标若被其他行人堵住长时间到不了，取消并恢复原目标，
        # 避免单次绕行吃掉几十秒（实测密集横穿场景曾出现绕行 34 s）。
        if (self.nav_kind == 'SIDE' and self.nav_state == 'RUNNING'
                and self._side_t0 is not None):
            side_el = now.nanoseconds * 1e-9 - self._side_t0.nanoseconds * 1e-9
            if side_el > float(self.get_parameter('t_side_max').value):
                self.get_logger().warn('绕行超时 %.1fs，取消并恢复原目标' % side_el)
                self.pending = 'RESUME'
                self._nav_cancel()

        if self.nav_state == 'CANCELED':
            act, self.pending = self.pending, ''
            if act == 'SIDE':
                sp = self._side_point()
                if sp is None:
                    self.pending = 'RESUME'
                else:
                    self._nav_start(sp[0], sp[1], sp[2], 'SIDE')
            elif act == 'BACKUP':
                self._start_backup()
            elif act == 'RESUME':
                self._nav_start(self.final[0], self.final[1], self.final[2], 'FINAL')
            else:
                self.nav_state = 'IDLE'
        elif self.nav_state == 'DONE':
            if self.nav_kind == 'SIDE':
                if self._side_yield:
                    # 让行到位：不立刻恢复原目标，先驻留等行人通过（速度置零）
                    self.get_logger().info('让行到位，驻留等待行人通过')
                    self._side_yield = False
                    self._yield_hold = True
                    self._yield_hold_t0 = now
                    self._set_mode('WAIT', now, force=True)
                    self.last_bypass_t = now.nanoseconds * 1e-9
                    self.nav_state = 'IDLE'
                    self.pending = ''
                else:
                    self.get_logger().info('绕行完成，恢复原目标')
                    # 先强制回到 CRUISE 并记下绕行时刻：否则本帧 mode 仍为 SIDESTEP，
                    # 恢复 FINAL 后立刻被再次取消（实测 trig_bypass 连涨、任务超时）。
                    self._set_mode('CRUISE', now, force=True)
                    self.last_bypass_t = now.nanoseconds * 1e-9
                    self.nav_state = 'IDLE'
                    self.pending = 'RESUME'
            elif self.nav_kind == 'BACKUP':
                self.nav_state = 'IDLE'
                self.pending = 'RESUME'
            else:
                self.task_status = 'DONE'
        elif self.nav_state == 'FAILED':
            if self.nav_kind in ('SIDE', 'BACKUP'):
                # 绕行/倒退失败：退回原目标，且冷却一段时间避免反复尝试
                self.nav_state = 'IDLE'
                self.pending = 'RESUME'
                self.last_bypass_t = now.nanoseconds * 1e-9
            else:
                self.task_status = 'FAILED'

        if self.nav_state == 'IDLE' and self.pending == 'RESUME' and self.final is not None:
            self.pending = ''
            # 恢复原目标前复位"卡死"基准：否则退一步/绕一下的净位移会被误判为
            # 长时间无进展，触发级联脱困（实测 clear=inf 时仍连续倒退）。
            self._anchor = None
            self._anchor_t = None
            self._nav_start(self.final[0], self.final[1], self.final[2], 'FINAL')

        # 触发绕行 / 让行
        if (self.mode in ('SIDESTEP', 'YIELD') and self.nav_state == 'RUNNING'
                and self.nav_kind == 'FINAL' and self.pending == ''):
            self._side_yield = (self.mode == 'YIELD')
            self.pending = 'SIDE'
            self._nav_cancel()
        # 触发脱困
        if (self.mode == 'ESCAPE' and self.nav_state == 'RUNNING'
                and self.nav_kind == 'FINAL' and self.pending == ''):
            self.pending = 'BACKUP'
            self._nav_cancel()

    # ==================================================================
    # 主循环
    # ==================================================================
    def _tick(self):
        now = self.get_clock().now()
        try:
            self._evaluate(now)

            if self.task_status == 'RUNNING':
                desired = self._desired_mode(now)
                self._set_mode(desired, now)
                if self.mode == 'WAIT':
                    self.wait_time += (now - self._last_tick).nanoseconds * 1e-9
                self._drive(now)
                self._progress_guard(now)

            self._publish_status(now)
        except Exception:  # 单帧异常不能让整个批次实验挂掉
            self.get_logger().error('决策循环异常：\n' + traceback.format_exc())
        self._last_tick = now

        if float(self.get_parameter('debug_log').value):
            dbg = (now - self._last_debug).nanoseconds * 1e-9
            if dbg > 1.0:
                self._last_debug = now
                nr = self.nearest_any
                self.get_logger().info(
                    'DBG cl=%d ped=%d near=%s clear=%.2f ttc=%.2f lat=%.2f cr=%d free=%.2f/%.2f'
                    % (getattr(self, 'n_clusters', 0), getattr(self, 'n_peds', 0),
                       'none' if nr is None else '(%.2f,%.2f,r=%.2f)' % (nr['x'], nr['y'], nr['r']),
                       self.clear_min if self.clear_min < 1e5 else -1.0, self.ttc,
                       self.lat_rate, int(self.crossing),
                       self.free_left, self.free_right))

    def _progress_guard(self, now):
        """停等/减速累计太久会导致 Nav2 进度检查器判失败，这里提前放开。"""
        if self.odom is None or self.mode not in ('WAIT', 'SLOW'):
            return
        if self._yield_hold:
            return   # 让行驻留是有意停留，不能当成"卡住"强行恢复巡航
        if self._anchor is None:
            self._anchor = self.odom
            self._anchor_t = now
            return
        moved = math.hypot(self.odom[0] - self._anchor[0], self.odom[1] - self._anchor[1])
        if moved > float(self.get_parameter('d_progress').value):
            self._anchor = self.odom
            self._anchor_t = now
            return
        idle = (now - self._anchor_t).nanoseconds * 1e-9
        if idle > float(self.get_parameter('stuck_guard').value):
            self.get_logger().warn('停等/减速累计 %.1fs 无进展，强制恢复巡航' % idle)
            self._anchor = self.odom
            self._anchor_t = now
            self._set_mode('CRUISE', now, force=True)

    def _publish_status(self, now):
        st = {
            'goal_id': self.goal_id,
            'status': self.task_status,
            'mode': self.mode,
            'nav': self.nav_state,
            'kind': self.nav_kind,
            'dist': round(self._dist_to_final(), 3),
            'elapsed': 0.0 if self.task_t0 is None else
                       round((now - self.task_t0).nanoseconds * 1e-9, 2),
            'trig_slow': self.trig['slow'],
            'trig_wait': self.trig['wait'],
            'trig_bypass': self.trig['bypass'],
            'trig_escape': self.trig['escape'],
            'wait_time': round(self.wait_time, 2),
            'switches': self.switches,
            'clear': round(self.clear_min, 3) if self.clear_min < 1e5 else -1.0,
            'ttc': round(self.ttc, 2) if self.ttc < 1e3 else -1.0,
            'free_l': round(self.free_left, 2),
            'free_r': round(self.free_right, 2),
        }
        msg = String()
        msg.data = json.dumps(st)
        self.status_pub.publish(msg)

    def shutdown(self):
        try:
            self._set_cap(float(self.get_parameter('v_cruise').value))
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = DecisionSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
