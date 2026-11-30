import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """阶段三建图入口：餐厅静态场景（无行人）+ slam_toolbox + RViz。

    用法：
        ros2 launch diff_chassis_nav slam.launch.py
    建图完成后保存地图：
        ros2 run nav2_map_server map_saver_cli -f <path>/restaurant
    """
    nav_share = get_package_share_directory('diff_chassis_nav')
    restaurant_share = get_package_share_directory('restaurant_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('use_rviz')

    slam_params_file = os.path.join(nav_share, 'config', 'slam_toolbox.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'slam.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Set to "false" to run headless.'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Set to "false" to skip RViz.'),

        # 餐厅静态场景（关闭行人）+ 底盘 + EKF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(restaurant_share, 'launch', 'restaurant.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'gui': gui,
                'enable_pedestrians': 'false',
            }.items(),
        ),

        # slam_toolbox 在线异步建图
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params_file, {'use_sim_time': use_sim_time}],
        ),

        # RViz：实时显示 /map、/scan、机器人模型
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
