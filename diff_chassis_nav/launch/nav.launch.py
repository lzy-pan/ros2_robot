import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _deep_merge(base, override):
    """递归合并 override 到 base（override 优先，dict 逐层合并，其余整体替换）。"""
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def _resolve_params_file(planner, user_file=''):
    """返回 Nav2 参数文件路径；mppi 时把覆盖配置合并后写到临时文件。

    user_file 非空时以其为基准（阶段五按组合生成临时 params 文件）。
    """
    if user_file:
        base_file = user_file
    else:
        nav_share = get_package_share_directory('diff_chassis_nav')
        base_file = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    if planner != 'mppi':
        return base_file

    nav_share = get_package_share_directory('diff_chassis_nav')
    overrides = os.path.join(nav_share, 'config', 'mppi_overrides.yaml')
    with open(base_file) as f:
        params = yaml.safe_load(f)
    with open(overrides) as f:
        over = yaml.safe_load(f)
    merged = _deep_merge(params, over)
    # FollowPath 整体替换：避免 DWB 专有键（sim_time/BaseObstacle.scale 等）残留
    merged['controller_server']['ros__parameters']['FollowPath'] = \
        over['controller_server']['ros__parameters']['FollowPath']

    merged_file = os.path.join(tempfile.gettempdir(), 'nav2_params_mppi_merged.yaml')
    with open(merged_file, 'w') as f:
        yaml.safe_dump(merged, f, sort_keys=False)
    return merged_file


def _launch_setup(context, *args, **kwargs):
    nav_share = get_package_share_directory('diff_chassis_nav')
    restaurant_share = get_package_share_directory('restaurant_sim')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    map_yaml = os.path.join(nav_share, 'maps', 'restaurant.yaml')
    rviz_config = os.path.join(nav2_bringup_share, 'rviz', 'nav2_default_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_pedestrians = LaunchConfiguration('enable_pedestrians')
    planner = LaunchConfiguration('local_planner').perform(context)
    user_params = LaunchConfiguration('params_file').perform(context)
    params_file = _resolve_params_file(planner, user_params)
    scenario_file = LaunchConfiguration('scenario_file').perform(context)
    restaurant_args = {
        'use_sim_time': use_sim_time,
        'gui': gui,
        'enable_pedestrians': enable_pedestrians,
    }
    if scenario_file:
        restaurant_args['scenario_file'] = scenario_file

    return [
        # 餐厅场景（默认无行人；阶段五动态实验用 enable_pedestrians:=true）+ 底盘 + EKF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(restaurant_share, 'launch', 'restaurant.launch.py')),
            launch_arguments=restaurant_args.items(),
        ),

        # Nav2 完整栈：map_server + AMCL + planner(NavFn) + controller(DWB/MPPI)
        # + bt_navigator + behavior_server + velocity_smoother + lifecycle 管理
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'map': map_yaml,
                'params_file': params_file,
                'autostart': 'true',
                'use_composition': 'False',
            }.items(),
        ),

        # RViz：显示 /map、/scan、机器人模型、全局/局部代价地图
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]


def generate_launch_description():
    """阶段四导航入口：静态餐厅场景 + Nav2 完整栈（map_server/AMCL/规划/控制）。

    用法：
        ros2 launch diff_chassis_nav nav.launch.py                          # DWB（默认）
        ros2 launch diff_chassis_nav nav.launch.py local_planner:=mppi      # MPPI
    下发目标：
        ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
          "{pose: {header: {frame_id: map}, pose: {position: {x: 2.2, y: 3.0}, \
          orientation: {w: 1.0}}}}"
    """
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Set to "false" to run headless.'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Set to "false" to skip RViz.'),
        DeclareLaunchArgument('enable_pedestrians', default_value='false',
                              description='Set to "true" for dynamic-pedestrian experiments (phase 5).'),
        DeclareLaunchArgument('local_planner', default_value='dwb',
                              description='Local planner: "dwb" (default) or "mppi" '
                                          '(merges config/mppi_overrides.yaml).'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='覆盖 Nav2 参数文件（空 = 包内 nav2_params.yaml）。'
                                          '阶段五每组实验用临时文件注入因子水平。'),
        DeclareLaunchArgument('scenario_file', default_value='',
                              description='行人场景 YAML（空 = restaurant_sim 默认 scenarios.yaml）。'
                                          '阶段六决策实验用冲突场景。'),
        OpaqueFunction(function=_launch_setup),
    ])
