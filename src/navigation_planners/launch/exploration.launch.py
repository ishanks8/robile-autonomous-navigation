import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # --- Paths ---
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')
    rviz_config_path = os.path.expanduser('~/.rviz2/AMR1.rviz')

    # --- 1. SLAM Toolbox (Online Synchronous) ---
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_sync_launch.py')
        ),
        # Ensure sim time is false for physical hardware
        launch_arguments={'use_sim_time': 'false'}.items()
    )

    # --- 2. RViz2 ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    # --- 3. Custom Planners (Delayed by 5 Seconds) ---
    delayed_planners = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='navigation_planners',
                executable='a_star_node',
                name='a_star_planner_node',
                output='screen',
                parameters=[{'use_sim_time': False}]
            ),
            Node(
                package='navigation_planners',
                executable='potential_field_node',
                name='potential_field_node',
                output='screen',
                parameters=[{'use_sim_time': False}]
            )
        ]
    )

    # --- 4. Frontier Explorer (Delayed by 8 Seconds) ---
    delayed_explorer = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='navigation_planners',
                executable='frontier_explorer_node',
                name='frontier_explorer_node',
                output='screen',
                parameters=[{'use_sim_time': False}]
            )
        ]
    )

    return LaunchDescription([
        slam_toolbox_launch,
        rviz_node,
        delayed_planners,
        delayed_explorer
    ])