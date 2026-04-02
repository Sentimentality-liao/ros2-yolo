from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='up_down',
            executable='usart_control',
            name='node_a',
            output='screen'
        ),

        Node(
            package='wheel_speed',
            executable='control_speeed',
            name='node_b',
            output='screen'
        ),
    ])