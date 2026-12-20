import os
import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    # Nodes
    direction_service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='direction_service',
        arguments=[],
        output='screen',
    )
    robot_patrol_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='patrol_with_service',
        arguments=[],
        output='screen',
    )
    pkg_prefix = get_package_share_directory('robot_patrol')
    rviz_path = os.path.join(pkg_prefix,'rviz','rviz_config.rviz')
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d',rviz_path],
        output='screen',
    )

    return launch.LaunchDescription([
        direction_service_node,
        robot_patrol_node,
        rviz_node
    ])