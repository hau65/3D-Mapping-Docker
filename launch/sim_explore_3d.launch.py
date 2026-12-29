import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_name = 'mobile_robot'
    pkg_share = get_package_share_directory(package_name)
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    default_model_path = os.path.join(pkg_share, 'urdf', 'mobile_robot_v3.urdf.xacro')
    default_world_path = os.path.join(pkg_share, 'worlds', 'sim_room.world')
    default_slam_params = os.path.join(pkg_share, 'config', 'mapper_params_online_async.yaml')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_explore_params.yaml')
    default_fusion_params = os.path.join(pkg_share, 'config', 'octomap_fusion.yaml')
    default_explore_params = os.path.join(pkg_share, 'config', 'frontier_explorer.yaml')
    default_rviz_config = os.path.join(pkg_share, 'config', 'rviz', 'explore_3d_config.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # ====================== SIMULATION BRINGUP ======================
    spawn_sim_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'spawn_sim_robot_v2.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'model': LaunchConfiguration('model'),
            'world': LaunchConfiguration('world'),
        }.items()
    )

    # ====================== SLAM TOOLBOX (2D MAP + map->odom TF) ======================
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            default_slam_params,
            {
                'use_sim_time': use_sim_time,
                'scan_topic': '/scan_filtered',
                'map_update_interval': 1.5,
            }
        ]
    )

    # ====================== NAV2 (NAVIGATION-ONLY, NO AMCL / MAP_SERVER) ======================
    nav2_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'params_file': default_nav2_params,
            'map_subscribe_transient_local': 'true',
        }.items()
    )

    # ====================== 3D POINTCLOUD CONVERSION ======================
    sensor_to_pointcloud3d = Node(
        package='mobile_robot',
        executable='sensor_to_pointcloud3d.py',
        name='sensor_to_pointcloud3d',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # ====================== BAYESIAN 3D OCTOMAP FUSION ======================
    bayesian_octomap_fusion = Node(
        package='mobile_robot',
        executable='bayesian_octomap_fusion_node',
        name='bayesian_octomap_fusion',
        output='screen',
        parameters=[
            default_fusion_params,
            {'use_sim_time': use_sim_time}
        ]
    )

    # ====================== MAP SAVER SERVICE ======================
    map_saver_service = Node(
        package='mobile_robot',
        executable='map_saver_service.py',
        name='map_saver_service',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    # ====================== FRONTIER EXPLORER (WFD) ======================
    frontier_explorer = Node(
        package='mobile_robot',
        executable='frontier_explorer.py',
        name='frontier_explorer',
        output='screen',
        parameters=[
            default_explore_params,
            {'use_sim_time': use_sim_time}
        ]
    )

    # ====================== RVIZ2 ======================
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', default_rviz_config]
    )

    # ====================== STAGED STARTUP ======================
    delayed_slam = TimerAction(period=5.0, actions=[slam_toolbox])
    delayed_pc3d = TimerAction(period=6.0, actions=[sensor_to_pointcloud3d])
    delayed_fusion = TimerAction(period=6.5, actions=[bayesian_octomap_fusion])
    delayed_nav2 = TimerAction(period=7.5, actions=[nav2_navigation])
    delayed_saver = TimerAction(period=8.0, actions=[map_saver_service])
    delayed_rviz2 = TimerAction(period=9.0, actions=[rviz2])
    delayed_explorer = TimerAction(period=12.0, actions=[frontier_explorer])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('model', default_value=default_model_path),
        DeclareLaunchArgument('world', default_value=default_world_path),

        spawn_sim_robot,
        delayed_slam,
        delayed_pc3d,
        delayed_fusion,
        delayed_nav2,
        delayed_saver,
        delayed_rviz2,
        delayed_explorer,
    ])
