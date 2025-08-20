from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Seer AGV Node
        Node(
            package='seer_agv_node',    
            executable='seer_agv_node',
            name='seer_agv_node',
            output='screen',
        ),

        # IK Solver Node
        Node(
            package='ik_solver_node',
            executable='ik_solver_node',
            name='ik_solver_node',
            output='screen',
        ),

        # Flexiv Arm Node
        Node(
            package='flexiv_arm_node',  
            executable='flexiv_arm_node',
            name='flexiv_arm_node',
            output='screen',
        ),
    ])

