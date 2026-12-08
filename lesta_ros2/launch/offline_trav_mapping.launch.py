from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('pcd_dir', description='Directory containing 0.pcd, 1.pcd, ...'),
        DeclareLaunchArgument('model_path', description='Four-input TorchScript model'),
    ]
    string_defaults = {
        'pose_file': '',
        'output_pcd': 'trav_map.pcd',
        'output_mode': 'probability',
    }
    float_defaults = {
        'scan_filter_range': '15.0',
        'scan_filter_range_x': LaunchConfiguration('scan_filter_range'),
        'scan_filter_range_y': LaunchConfiguration('scan_filter_range'),
        'min_x_threshold': '0.0',
        'min_height_threshold': '-2.0',
        'max_height_threshold': '-0.8',
        'map_length_x': '70.0',
        'map_length_y': '70.0',
        'grid_resolution': '0.1',
        'pca_radius': '0.3',
        'binary_threshold': '0.5',
    }
    arguments.extend(
        DeclareLaunchArgument(name, default_value=default)
        for name, default in {**string_defaults, **float_defaults}.items()
    )
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=str)
        for name in ('pcd_dir', 'model_path', *string_defaults)
    }
    parameters.update({
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in float_defaults
    })
    return LaunchDescription([
        *arguments,
        Node(
            package='lesta_ros2',
            executable='offline_trav_mapping_node',
            output='screen',
            parameters=[parameters],
        ),
    ])
