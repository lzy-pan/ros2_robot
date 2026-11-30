import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """阶段四导航入口：静态餐厅场景 + Nav2 完整栈（map_server/AMCL/规划/控制）。

    用法：
        ros2 launch diff_chassis_nav nav.launch.py
    下发目标：
        ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
          "{pose: {header: {frame_id: map}, pose: {position: {x: 3.3, y: 3.0}, \
          orientation: {w: 1.0}}}}"
    """
    nav_share = get_package_share_directory('diff_chassis_nav')
    restaurant_share = get_package_share_directory('restaurant_sim')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    map_yaml = os.path.join(nav_share, 'maps', 'restaurant.yaml')
    params_file = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(nav2_bringup_share, 'rviz', 'nav2_default_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')
    enable_pedestrians = LaunchConfiguration('enable_pedestrians')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Set to "false" to run headless.'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Set to "false" to skip RViz.'),
        DeclareLaunchArgument('enable_pedestrians', default_value='false',
                              description='Set to "true" for dynamic-pedestrian experiments (phase 5).'),

        # 餐厅场景（默认无行人；阶段五动态实验用 enable_pedestrians:=true）+ 底盘 + EKF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(restaurant_share, 'launch', 'restaurant.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'gui': gui,
                'enable_pedestrians': enable_pedestrians,
            }.items(),
        ),

        # Nav2 完整栈：map_server + AMCL + planner(NavFn) + controller(DWB)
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
    ])
