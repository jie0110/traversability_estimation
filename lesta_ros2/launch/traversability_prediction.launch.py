import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lesta_ros2')

    return LaunchDescription([
        # Traversability Prediction
        Node(
            package='lesta_ros2',
            executable='trav_prediction_node',
            name='lesta_trav_prediction',
            output='screen',
            parameters=[
                os.path.join(share_dir, 'config', 'trav_prediction_node.yaml'),
                os.path.join(share_dir, 'config', 'include',
                             'feature_extraction_params.yaml'),
            ],
        ),

        # Feature Visualization
        Node(
            package='grid_map_visualization',
            executable='grid_map_visualization',
            name='trav_feature_visualization',
            output='log',
            parameters=[
                os.path.join(share_dir, 'config', 'include',
                             'feature_visualization.yaml'),
            ],
        ),

        # Rviz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_traversability_prediction',
            output='log',
            arguments=['-d', os.path.join(share_dir, 'launch', 'include',
                                          'traversability_prediction.rviz')],
        ),
    ])
