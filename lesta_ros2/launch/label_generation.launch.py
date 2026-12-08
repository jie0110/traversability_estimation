import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('lesta_ros2')

    return LaunchDescription([
        # Traversability Label Generation
        Node(
            package='lesta_ros2',
            executable='label_generation_node',
            name='lesta_label_generation',
            output='screen',
            parameters=[
                os.path.join(share_dir, 'config', 'label_generation_node.yaml'),
                os.path.join(share_dir, 'config', 'include',
                             'feature_extraction_params.yaml'),
            ],
        ),

        # Rviz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz_label_generation',
            output='log',
            arguments=['-d', os.path.join(share_dir, 'launch', 'include',
                                          'label_generation.rviz')],
        ),
    ])
