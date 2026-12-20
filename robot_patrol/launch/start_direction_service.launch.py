import os
import launch
import launch_ros.actions

def generate_launch_description():
    
    # Nodes
    direction_service_node = launch_ros.actions.Node(
        package='robot_patrol',
        executable='direction_service',
        arguments=[],
        output='screen',
    )

    return launch.LaunchDescription([
        direction_service_node
    ])