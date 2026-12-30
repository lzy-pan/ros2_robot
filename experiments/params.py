#!/usr/bin/env python3
"""阶段五实验：因子水平、正交表、Nav2 参数映射、任务定义。

所有常量集中在此，便于复现与修改。
"""

# ---------------------------------------------------------------------------
# 因子与水平（任务规划书 6.1）
# ---------------------------------------------------------------------------
# v_p : 行人速度（m/s），作用于所有行人
# r_inf: 膨胀半径 inflation_radius（m），局部 + 全局代价地图
# w_obs: 障碍代价权重（cost_scaling_factor 越大越"怕"障碍；
#        BaseObstacle.scale 越大越"怕"障碍）
# t_fwd: DWB 前向仿真时长 sim_time（s）

FACTORS = {
    'v_p':   {'label': '行人速度',          'levels': [0.15, 0.25, 0.35], 'unit': 'm/s'},
    'r_inf': {'label': '膨胀半径',          'levels': [0.30, 0.40, 0.50], 'unit': 'm'},
    'w_obs': {'label': '障碍代价权重',      'levels': ['低', '中', '高']},
    't_fwd': {'label': '前向仿真时长',      'levels': [2.0, 2.5, 3.0], 'unit': 's'},
}

# w_obs 水平 → (cost_scaling_factor, BaseObstacle.scale)
# 基线（nav2_params.yaml）恰好是"中"：3.0 / 0.30
W_OBS_MAP = {
    '低': {'cost_scaling_factor': 5.0, 'BaseObstacle.scale': 0.10},
    '中': {'cost_scaling_factor': 3.0, 'BaseObstacle.scale': 0.30},
    '高': {'cost_scaling_factor': 2.0, 'BaseObstacle.scale': 0.60},
}

# ---------------------------------------------------------------------------
# 正交表 L9(3^4)：4 因子 3 水平，9 组（Taguchi 标准 L9）
# 每列取值 0/1/2 对应各因子 levels 下标
# ---------------------------------------------------------------------------
L9 = [
    # v_p  r_inf  w_obs  t_fwd
    [0, 0, 0, 0],
    [0, 1, 1, 1],
    [0, 2, 2, 2],
    [1, 0, 1, 2],
    [1, 1, 2, 0],
    [1, 2, 0, 1],
    [2, 0, 2, 1],
    [2, 1, 0, 2],
    [2, 2, 1, 0],
]

# ---------------------------------------------------------------------------
# 基准任务（map 系坐标，同 run_baseline.py；由 tasks.yaml 的 Gazebo 坐标 y+3.0 换算）
# ---------------------------------------------------------------------------
TASKS = [
    {'id': 'straight_channel', 'type': '直通道',
     'start': (-3.3, 3.0, 0.0), 'goal': (2.2, 3.0, 0.0)},
    {'id': 'corner', 'type': '拐角',
     'start': (-1.175, -0.5, 0.0), 'goal': (3.6, 6.5, 0.0)},
    {'id': 'narrow_passage', 'type': '窄通道',
     'start': (-3.6, 6.5, 0.0), 'goal': (-3.6, -0.5, 0.0)},
    # 阶段六决策实验：几何与直通道相同，仅行人场景换成"真冲突"场景，
    # 用于让减速/停等/绕行/脱困四档决策被真正触发。
    {'id': 'conflict_cross', 'type': '横穿冲突',
     'start': (-3.3, 3.0, 0.0), 'goal': (2.2, 3.0, 0.0)},
    {'id': 'conflict_headon', 'type': '对向冲突',
     'start': (-3.3, 3.0, 0.0), 'goal': (2.2, 3.0, 0.0)},
]

# map → Gazebo world 偏移（/odom 为 world 系；teleport 用 world 坐标）
MAP_TO_WORLD_OFFSET = (0.0, -3.0)

# 机器人足印（同 nav2_params.yaml，base_footprint 系，单位 m）
ROBOT_FOOTPRINT = [
    (-0.22, -0.2339), (-0.22, 0.2339),
    (0.22, 0.2339), (0.22, -0.2339),
]

# 行人圆柱半径（pedestrian/model.sdf）
PEDESTRIAN_RADIUS = 0.22

# 目标容差（与 nav2 general_goal_checker 一致）
XY_GOAL_TOLERANCE = 0.25

# ---------------------------------------------------------------------------
# Nav2 参数在线切换映射（仅 inflation / cost_scaling 支持运行时修改）
# 键为"逻辑参数名"，值为 (节点名, 参数全名)。参数全名以 `ros2 param list` 为准。
# 注意：DWB 的 sim_time、BaseObstacle.scale 只在 initialize 读取，
#       运行时 set 不生效，必须通过每组重启的 params 文件注入（见 nav2_yaml_overrides）。
# ---------------------------------------------------------------------------
NAV2_PARAM_NODES = {
    # 膨胀半径 / 障碍代价：局部与全局代价地图各自一份
    # （注意：nav2 costmap 节点为双命名空间，实测 ros2 node list 显示
    #   /local_costmap/local_costmap 与 /global_costmap/global_costmap）
    'local_inflation_radius': ('local_costmap/local_costmap', 'inflation_layer.inflation_radius'),
    'local_cost_scaling':     ('local_costmap/local_costmap', 'inflation_layer.cost_scaling_factor'),
    'global_inflation_radius': ('global_costmap/global_costmap', 'inflation_layer.inflation_radius'),
    'global_cost_scaling':    ('global_costmap/global_costmap', 'inflation_layer.cost_scaling_factor'),
    # DWB 前向仿真时长 / 障碍 footprint critic 权重
    'sim_time':               ('controller_server', 'FollowPath.sim_time'),
    'base_obstacle_scale':    ('controller_server', 'FollowPath.BaseObstacle.scale'),
}

# 应用一组因子水平到 Nav2（返回 [(节点, 参数, 值), ...]）
def nav2_param_updates(combo):
    """combo: dict，键为因子名（v_p/r_inf/w_obs/t_fwd）。"""
    r_inf = combo['r_inf']
    w_obs = W_OBS_MAP[combo['w_obs']]
    t_fwd = combo['t_fwd']
    updates = []
    for key in ('local_inflation_radius', 'global_inflation_radius'):
        node, pname = NAV2_PARAM_NODES[key]
        updates.append((node, pname, float(r_inf)))
    for key in ('local_cost_scaling', 'global_cost_scaling'):
        node, pname = NAV2_PARAM_NODES[key]
        updates.append((node, pname, float(w_obs['cost_scaling_factor'])))
    node, pname = NAV2_PARAM_NODES['sim_time']
    updates.append((node, pname, float(t_fwd)))
    node, pname = NAV2_PARAM_NODES['base_obstacle_scale']
    updates.append((node, pname, float(w_obs['BaseObstacle.scale'])))
    return updates


def nav2_yaml_overrides(combo):
    """combo → nav2_params.yaml 的嵌套覆盖，供每组重启时注入。

    DWB 的 sim_time / BaseObstacle.scale 是静态参数，必须重启 controller_server
    才能生效；因此 L9 每组都用一个临时 params 文件重新 launch。
    """
    r_inf = float(combo['r_inf'])
    w = W_OBS_MAP[combo['w_obs']]
    infl = {
        'inflation_radius': r_inf,
        'cost_scaling_factor': float(w['cost_scaling_factor']),
    }
    return {
        'local_costmap': {'local_costmap': {'ros__parameters': {
            'inflation_layer': dict(infl)}}},
        'global_costmap': {'global_costmap': {'ros__parameters': {
            'inflation_layer': dict(infl)}}},
        'controller_server': {'ros__parameters': {'FollowPath': {
            'sim_time': float(combo['t_fwd']),
            'BaseObstacle': {'scale': float(w['BaseObstacle.scale'])},
        }}},
    }


def combo_from_row(row):
    """L9 行（下标列表）→ 因子值 dict。"""
    keys = ['v_p', 'r_inf', 'w_obs', 't_fwd']
    return {
        'v_p': FACTORS['v_p']['levels'][row[0]],
        'r_inf': FACTORS['r_inf']['levels'][row[1]],
        'w_obs': FACTORS['w_obs']['levels'][row[2]],
        't_fwd': FACTORS['t_fwd']['levels'][row[3]],
    }
