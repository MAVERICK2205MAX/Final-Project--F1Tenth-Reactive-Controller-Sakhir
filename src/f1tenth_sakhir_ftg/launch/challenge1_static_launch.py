"""Launch Challenge 1: Sakhir 5-Static-Obstacle Follow-the-Gap + HUD."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('f1tenth_sakhir_ftg')
    config_yaml = os.path.join(pkg_share, 'config', 'challenge1_static.yaml')
    ftg_params_yaml = os.path.join(pkg_share, 'config', 'ftg_params.yaml')
    map_base = os.path.join(pkg_share, 'maps', 'Sakhir_obs_map')
    map_yaml = map_base + '.yaml'
    centerline_csv = os.path.join(pkg_share, 'maps', 'sakhir_centerline.csv')
    obstacles_yaml = os.path.join(pkg_share, 'maps', 'sakhir_obstacles.yaml')
    xacro_path = os.path.join(pkg_share, 'urdf', 'racecar.xacro')
    rviz_cfg = os.path.join(pkg_share, 'rviz', 'sakhir.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    enable_gui_hud = LaunchConfiguration('enable_gui_hud')
    sim_steps_per_tick = LaunchConfiguration('sim_steps_per_tick')
    sim_speed_multiplier = LaunchConfiguration('sim_speed_multiplier')
    record_bag = LaunchConfiguration('record_bag')
    bag_name = LaunchConfiguration('bag_name')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('enable_gui_hud', default_value='true'),
        DeclareLaunchArgument('sim_steps_per_tick', default_value='1'),
        DeclareLaunchArgument('sim_speed_multiplier', default_value='2.3'),
        DeclareLaunchArgument('record_bag', default_value='false'),
        DeclareLaunchArgument('bag_name', default_value='f1tenth_run_01'),

        Node(
            package='f1tenth_sakhir_ftg',
            executable='multi_agent_gym_bridge',
            name='multi_agent_gym_bridge',
            output='screen',
            parameters=[
                config_yaml,
                {
                    'map_path': map_base,
                    'sim_steps_per_tick': sim_steps_per_tick,
                    'sim_speed_multiplier': sim_speed_multiplier,
                },
            ],
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[
                {'yaml_filename': map_yaml},
                {'topic': 'map'},
                {'frame_id': 'map'},
                {'use_sim_time': False},
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[
                {'use_sim_time': False},
                {'autostart': True},
                {'node_names': ['map_server']},
            ],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='ego_robot_state_publisher',
            parameters=[{
                'robot_description': Command([
                    'xacro ', xacro_path, ' car_name:=ego_racecar "body_rgba:=0.15 0.55 1.0 1.0"'
                ])
            }],
            remappings=[('/robot_description', '/ego_robot_description')],
        ),
        Node(
            package='f1tenth_sakhir_ftg',
            executable='sakhir_visualizer',
            name='sakhir_visualizer',
            output='screen',
            parameters=[{
                'map_yaml': map_yaml,
                'centerline_csv': centerline_csv,
                'obstacles_yaml': obstacles_yaml,
                'show_obstacles': True,
                'start_x': -0.026,
                'start_y': 0.0,
                'start_theta': 1.5263,
            }],
        ),
        Node(
            package='f1tenth_sakhir_ftg',
            executable='ftg_controller',
            name='ftg_controller_ego',
            output='screen',
            parameters=[
                config_yaml,
                ftg_params_yaml,
                {'csv_report_path': '/home/admin1/f1tenth_final/sakhir_lap_report_phase1.csv'},
            ],
        ),
        Node(
            package='f1tenth_sakhir_ftg',
            executable='lap_timer_hud',
            name='lap_timer_hud',
            output='screen',
            parameters=[{
                'student_name': 'ISLAM KAZI MD MAJHARUL',
                'student_id': '20251588',
                'challenge_title': 'Challenge 1: Static Obstacles (5 Obstacles on Sakhir)',
                'target_laps': 10,
                'start_x': -0.026,
                'start_y': 0.0,
                'start_theta': 1.5263,
                'min_lap_time': 20.0,
                'centerline_csv': centerline_csv,
                'num_agent': 1,
                'agent_namespaces': ['ego_racecar'],
                'enable_gui_hud': enable_gui_hud,
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_cfg],
            condition=IfCondition(use_rviz),
        ),
        ExecuteProcess(
            cmd=[
                'ros2', 'bag', 'record', '-a', '-o',
                PathJoinSubstitution(['/home/admin1/f1tenth_final/rosbags', bag_name]),
            ],
            output='screen',
            condition=IfCondition(record_bag),
        ),
    ])
