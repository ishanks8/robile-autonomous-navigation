import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    pkg_share = get_package_share_directory('navigation_planners')

    default_map_path = os.path.join(pkg_share, 'maps', 'my_lab_map5new.yaml')
    default_params_file = os.path.join(pkg_share, 'config', 'nav2_params.yaml')

    # Optional RViz layout. Without it, RViz opens with its default view.
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config', default_value='', description='Path to an RViz config file'
    )

    map_yaml_arg = DeclareLaunchArgument(
        'map', default_value=default_map_path, description='Path to map yaml'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false', description='Use sim time'
    )
    params_file_arg = DeclareLaunchArgument(
        'params_file', default_value=default_params_file, description='Path to Nav2 params'
    )

    # Launch ONLY Map Server + AMCL (No custom planners)
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
            'autostart': 'true'
        }.items()
    )

    # Launch RViz2 immediately
    rviz_node = OpaqueFunction(function=launch_rviz)

    return LaunchDescription([
        map_yaml_arg,
        use_sim_time_arg,
        params_file_arg,
        rviz_config_arg,
        localization_launch,
        rviz_node
    ])
