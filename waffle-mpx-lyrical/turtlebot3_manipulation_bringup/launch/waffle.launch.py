"""Isaac Sim only: Waffle Pi without arm or cameras (3RobotRMF fleet), wheels over /isaac/* topics.

Real robots are brought up with robot.launch.py; this file is used by real_rmf.bash SIM=1.
"""
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    model = xacro.process_file(str(Path(share('turtlebot3_manipulation_description')) / 'urdf/waffle_pi.urdf.xacro'),
                               mappings={'use_sim': 'true'}).toxml()
    config = str(Path(share('turtlebot3_manipulation_bringup')) / 'config/hardware_controller_manager.yaml')
    clock = {'use_sim_time': True}
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, config]),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'diff_drive_controller', '--param-file', config,
                        '--activate-as-group', '--switch-timeout', '120', '--controller-ros-args',
                        '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom']),
    ])
