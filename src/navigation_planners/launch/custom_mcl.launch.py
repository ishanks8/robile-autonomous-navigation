import os
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node

def generate_launch_description():

    # --- File Paths ---
    map_path = '/home/vishv/amr-team-VBI/src/my_lab_map5new.yaml'
    rviz_config_path = os.path.expanduser('~/.rviz2/AMR1.rviz')

    # --- Step 1: Standalone Map Server & Lifecycle Manager ---
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_path,
            'use_sim_time': False
        }]
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_mapper',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    # --- Step 2: Custom Particle Filter Node ---
    custom_mcl_node = Node(
        package='navigation_planners',
        executable='particle_filter_node',
        name='custom_mcl_node',
        output='screen',
        parameters=[{
            'use_sim_time': False
        }]
    )

    # --- Step 3: RViz2 ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    # --- Step 4: Custom Planners (With an 8-Second Delay) ---
    # We delay the brain and driver so the map and TF tree have time to initialize
    delayed_planners = TimerAction(
        period=8.0,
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

    return LaunchDescription([
        map_server_node,
        lifecycle_manager_node,
        custom_mcl_node,
        rviz_node,
        delayed_planners
    ])