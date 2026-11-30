import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """仅仿真入口：Gazebo + 机器人状态发布 + 里程计/IMU 融合。

    分层约定（阶段一任务 3）：
      sim.launch.py   仿真平台（本文件）：Gazebo + RSP + spawn + EKF
      slam.launch.py  在 sim 基础上叠加 slam_toolbox（阶段三）
      nav.launch.py   加载已有地图 + Nav2（阶段四）
      full.launch.py  全部串联
    """
    pkg_share = get_package_share_directory('diff_chassis')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Set to "false" to run headless.'),

        # 纯仿真：gzserver + gzclient + robot_state_publisher + spawn_entity
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'gui': gui,
            }.items(),
        ),

        # 里程计 / IMU 融合：发布 odom -> base_footprint TF
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'ekf.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
    ])
