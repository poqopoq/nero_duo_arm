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
    sam_backend = LaunchConfiguration('sam_backend')
    sam_device = LaunchConfiguration('sam_device')
    sam_threads = LaunchConfiguration('sam_threads')
    sam_mask_selection = LaunchConfiguration('sam_mask_selection')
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
            '--backend', sam_backend,
            '--model-id', sam_model_id,
            '--mask-selection', sam_mask_selection,
            '--device', sam_device,
            '--threads', sam_threads,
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
        DeclareLaunchArgument('target_force_n', default_value='0.20'),
        DeclareLaunchArgument(
            'start_sam_service', default_value='false',
            description=(
                'Start the local SAM HTTP service. Default is false because '
                'deployment.scripts/remote_sam.sh exposes remote SAM on the '
                'same 127.0.0.1:8765 endpoint')),
        DeclareLaunchArgument(
            'sam_python',
            default_value='/home/work/miniforge3/envs/lerobot/bin/python',
            description='Local Python with torch and transformers for SAM'),
        DeclareLaunchArgument(
            'sam_backend', default_value='auto',
            description='SAM backend: auto, sam, or sam2'),
        DeclareLaunchArgument(
            'sam_device', default_value='cpu',
            description=(
                'Device for a locally started SAM service: cpu or cuda')),
        DeclareLaunchArgument(
            'sam_mask_selection', default_value='auto',
            description='Mask selection: auto, score, or smallest'),
        DeclareLaunchArgument(
            'sam_threads', default_value='8',
            description='PyTorch CPU threads for local SAM'),
        DeclareLaunchArgument(
            'sam_model_id', default_value='facebook/sam2.1-hiera-tiny',
            description='Hugging Face SAM model id'),
        sam_service,
        adaptive,
        detector,
        flow,
    ])
