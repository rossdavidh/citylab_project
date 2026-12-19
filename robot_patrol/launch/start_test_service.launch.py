import os
import launch
import launch_ros.actions

def generate_launch_description():
    
    # Nodes
    test_direction_service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='test_direction_service',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        test_direction_service_node
    ])