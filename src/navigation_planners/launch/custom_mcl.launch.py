import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_rviz(context):
    """Start RViz, loading a layout only if rviz_config was given."""
    config = LaunchConfiguration('rviz_config').perform(context)
    return [Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.expanduser(config)] if config else [],
        output='screen'
    )]


def generate_launch_description():

    # --- File Paths ---
    # The lab map is installed with the package; override with map:=/path/to/map.yaml
    default_map_path = os.path.join(
        get_package_share_directory('navigation_planners'), 'maps', 'my_lab_map5new.yaml')
    map_yaml_arg = DeclareLaunchArgument(
        'map', default_value=default_map_path, description='Path to map yaml'
    )

    # Optional RViz layout. Without it, RViz opens with its default view.
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value='', description='Path to an RViz config file'
    )

    # --- Step 1: Standalone Map Server & Lifecycle Manager ---
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': LaunchConfiguration('map'),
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
    rviz_node = OpaqueFunction(function=launch_rviz)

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
        map_yaml_arg,
        rviz_config_arg,
        map_server_node,
        lifecycle_manager_node,
        custom_mcl_node,
        rviz_node,
        delayed_planners
    ])
