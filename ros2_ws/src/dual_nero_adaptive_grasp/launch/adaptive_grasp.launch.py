import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    side = LaunchConfiguration('side').perform(context)
    dry_run = LaunchConfiguration('dry_run').perform(context)
    enable_motion = LaunchConfiguration('enable_motion').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    target_force_text = LaunchConfiguration(
        'target_force_n').perform(context).strip()
    overrides = {
        'side': side,
        'dry_run': dry_run.strip().lower() in {'1', 'true', 'yes', 'on'},
        'enable_motion': (
            enable_motion.strip().lower() in {'1', 'true', 'yes', 'on'}),
    }
    if target_force_text:
        try:
            overrides['target_force_n'] = float(target_force_text)
        except ValueError as exc:
            raise RuntimeError(
                'target_force_n must be numeric when provided') from exc
    return [Node(
        package='dual_nero_adaptive_grasp',
        executable='adaptive_grasp_node',
        name=PythonExpression(["'", side, "_adaptive_grasp'"]),
        output='screen',
        parameters=[params_file, overrides],
    )]


def generate_launch_description() -> LaunchDescription:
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
            'target_force_n', default_value='',
            description=(
                'Optional initial normal-force target override. Empty uses '
                'the value from params_file.')),
        DeclareLaunchArgument(
            'params_file', default_value=default_params_file,
            description='Parameter YAML, defaults to package config'),
        OpaqueFunction(function=_launch_setup),
    ])
