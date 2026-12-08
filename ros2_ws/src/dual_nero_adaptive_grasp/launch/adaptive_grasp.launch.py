import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    side = LaunchConfiguration('side')
    dry_run = LaunchConfiguration('dry_run')
    enable_motion = LaunchConfiguration('enable_motion')
    target_force_n = LaunchConfiguration('target_force_n')
    params_file = LaunchConfiguration('params_file')
    default_params_file = os.path.join(
        get_package_share_directory('dual_nero_adaptive_grasp'),
        'config', 'adaptive_grasp.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'side', default_value='right',
            description='Gripper side: left or right'),
        DeclareLaunchArgument(
            'dry_run', default_value='true',
            description='Run the controller without publishing motion'),
        DeclareLaunchArgument(
            'enable_motion', default_value='false',
            description='Allow publishing position_cmd when dry_run=false'),
        DeclareLaunchArgument(
            'target_force_n', default_value='0.20',
            description='Initial normal force target in calibrated units'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='Parameter YAML, defaults to package config'),
        Node(
            package='dual_nero_adaptive_grasp',
            executable='adaptive_grasp_node',
            name=PythonExpression([
                "'", side, "_adaptive_grasp'"
            ]),
            output='screen',
            parameters=[
                params_file,
                {
                    'side': ParameterValue(side, value_type=str),
                    'dry_run': ParameterValue(dry_run, value_type=bool),
                    'enable_motion': ParameterValue(
                        enable_motion, value_type=bool),
                    'target_force_n': ParameterValue(
                        target_force_n, value_type=float),
                },
            ],
        ),
    ])
