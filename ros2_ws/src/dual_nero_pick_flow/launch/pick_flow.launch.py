import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    side = LaunchConfiguration('side')
    dry_run = LaunchConfiguration('dry_run')
    enable_motion = LaunchConfiguration('enable_motion')
    target_force_n = LaunchConfiguration('target_force_n')
    start_sam_service = LaunchConfiguration('start_sam_service')
    sam_python = LaunchConfiguration('sam_python')
    sam_model_id = LaunchConfiguration('sam_model_id')

    adaptive_share = get_package_share_directory(
        'dual_nero_adaptive_grasp')
    flow_share = get_package_share_directory('dual_nero_pick_flow')
    adaptive_launch = os.path.join(
        adaptive_share, 'launch', 'adaptive_grasp.launch.py')
    flow_params = os.path.join(flow_share, 'config', 'pick_flow.yaml')
    sam_detector_params = os.path.join(
        flow_share, 'config', 'sam_detector.yaml')
    sam_service_script = os.path.join(
        flow_share, 'scripts', 'sam_service.py')

    adaptive = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(adaptive_launch),
        launch_arguments={
            'side': side,
            'dry_run': dry_run,
            'enable_motion': enable_motion,
            'target_force_n': target_force_n,
        }.items(),
    )
    sam_service = ExecuteProcess(
        cmd=[
            sam_python, sam_service_script,
            '--host', '127.0.0.1',
            '--port', '8765',
            '--model-id', sam_model_id,
            '--device', 'cpu',
            '--threads', '2',
        ],
        output='screen',
        condition=IfCondition(start_sam_service),
    )
    detector = Node(
        package='dual_nero_pick_flow',
        executable='sam_object_detector',
        name='sam_object_detector',
        output='screen',
        parameters=[sam_detector_params],
    )
    flow = Node(
        package='dual_nero_pick_flow',
        executable='pick_flow_node',
        name='dual_nero_pick_flow',
        output='screen',
        parameters=[
            flow_params,
            {
                'side': ParameterValue(side, value_type=str),
                'dry_run': ParameterValue(dry_run, value_type=bool),
                'enable_motion': ParameterValue(
                    enable_motion, value_type=bool),
            },
        ],
    )
    return LaunchDescription([
        DeclareLaunchArgument('side', default_value='right'),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('target_force_n', default_value='4.0'),
        DeclareLaunchArgument(
            'start_sam_service', default_value='true',
            description='Start the standalone SAM HTTP service'),
        DeclareLaunchArgument(
            'sam_python', default_value='/home/work/miniforge3/envs/lerobot/bin/python',
            description='Python with torch and transformers for SAM'),
        DeclareLaunchArgument(
            'sam_model_id', default_value='facebook/sam-vit-base',
            description='Hugging Face SAM model id'),
        sam_service,
        adaptive,
        detector,
        flow,
    ])
