import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """餐厅场景完整仿真：world + 底盘 + EKF + 动态行人。"""
    restaurant_share = get_package_share_directory('restaurant_sim')
    diff_chassis_share = get_package_share_directory('diff_chassis')
    gazebo_share = get_package_share_directory('gazebo_ros')

    world = os.path.join(restaurant_share, 'worlds', 'restaurant.world')
    gazebo_params = os.path.join(diff_chassis_share, 'config', 'gazebo_params.yaml')
    default_scenario = os.path.join(restaurant_share, 'config', 'scenarios.yaml')
    scenario_arg = LaunchConfiguration('scenario_file')

    urdf_file = os.path.join(diff_chassis_share, 'urdf', 'diff_chassis.urdf')
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    enable_pedestrians = LaunchConfiguration('enable_pedestrians')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Set to "false" to run headless.'),
        DeclareLaunchArgument('enable_pedestrians', default_value='true',
                              description='Set to "false" for static mapping (no pedestrians).'),
        DeclareLaunchArgument('scenario_file', default_value=default_scenario,
                              description='行人场景 YAML（阶段六决策实验可用冲突场景）'),

        # Gazebo 服务端：加载餐厅 world（行人由 planar_move 插件经 cmd_vel 驱动，
        # 无需 state 插件的 set/get_model_state）
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzserver.launch.py')),
            launch_arguments={
                'world': world,
                'params_file': gazebo_params,
            }.items(),
        ),

        # Gazebo 客户端
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_share, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(gui),
        ),

        # 底盘：状态发布 + spawn
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=['-topic', 'robot_description',
                       '-entity', 'diff_chassis',
                       # 初始停在南侧空区（y=-3.0），避开行人路径，
                       # 避免行人1横穿主通道时把静止机器人撞开
                       '-x', '0.0', '-y', '-3.0', '-z', '0.05'],
        ),

        # 里程计 / IMU 融合
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(diff_chassis_share, 'launch', 'ekf.launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),

        # 动态行人控制器（建图时可通过 enable_pedestrians:=false 关闭）
        Node(
            package='restaurant_sim',
            executable='pedestrian_controller.py',
            name='pedestrian_controller',
            output='screen',
            condition=IfCondition(enable_pedestrians),
            parameters=[{
                'scenario_file': scenario_arg,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])
