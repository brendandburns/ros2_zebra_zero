import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def create_robot_description(context):
    share = get_package_share_directory('zebra_zero')
    controllers = os.path.join(share, 'config', context.launch_configurations['controller_config'])
    document = xacro.process_file(
        os.path.join(share, 'urdf', 'arm.urdf.xacro'),
        mappings={
            'ros2_control_hardware_type': 'gz',
            'gazebo_controllers': controllers,
            'visual_mesh_prefix': 'package://',
        },
    )
    return [
        SetLaunchConfiguration('robot_desc', document.toprettyxml(indent='  ')),
        SetLaunchConfiguration('controllers_path', controllers),
    ]


def generate_launch_description():
    description = {
        'robot_description': ParameterValue(LaunchConfiguration('robot_desc'), value_type=str),
        'use_sim_time': True,
    }
    controllers = LaunchConfiguration('controllers_path')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'gz_args', default_value='-r empty.sdf',
            description='Arguments passed to Gazebo Sim; use "-s -r empty.sdf" for headless mode',
        ),
        DeclareLaunchArgument(
            'controller_config', default_value='zebra_zero.yaml',
            description='Controller configuration file in the zebra_zero config directory',
        ),
        OpaqueFunction(function=create_robot_description),
        gazebo,
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
            output='screen',
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[description], output='screen',
        ),
        Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'default', '-name', 'zebra_zero', '-topic', 'robot_description'],
            output='screen',
        ),
        Node(
            package='controller_manager', executable='spawner',
            arguments=[
                'joint_state_broadcaster', '-c', '/controller_manager',
                '--controller-manager-timeout', '120', '--param-file', controllers,
            ],
            output='screen',
        ),
        Node(
            package='controller_manager', executable='spawner',
            arguments=[
                'position_controller', 'velocity_controller', 'zerog_controller',
                'trajectory_controller', '-c', '/controller_manager',
                '--controller-manager-timeout', '120', '--param-file', controllers, '--inactive',
            ],
            output='screen',
        ),
    ])
