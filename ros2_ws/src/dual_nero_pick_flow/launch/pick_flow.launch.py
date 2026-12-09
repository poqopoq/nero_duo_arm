import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


TASK_PROFILES = ('current', 'paper_tube')
TASK_PROFILE_FILES = (
    'adaptive_grasp.yaml',
    'pick_flow.yaml',
    'sam_detector.yaml',
)


def resolve_task_profile(flow_share: str, task_profile: str) -> tuple[Path, ...]:
    """Return the three parameter files for a validated task profile."""
    name = str(task_profile).strip()
    if name not in TASK_PROFILES:
        choices = ', '.join(TASK_PROFILES)
        raise RuntimeError(
            f"unknown task_profile '{name}'; expected one of: {choices}")
    profile_dir = Path(flow_share) / 'config' / 'profiles' / name
    paths = tuple(profile_dir / filename for filename in TASK_PROFILE_FILES)
    missing = [str(path) for path in paths if not path.is_file()]
    if missing:
        raise RuntimeError(
            f"task profile '{name}' is incomplete; missing: "
            f"{', '.join(missing)}")
    return paths


def _launch_setup(context, *args, **kwargs):
    side = LaunchConfiguration('side').perform(context)
    dry_run = LaunchConfiguration('dry_run').perform(context)
    enable_motion = LaunchConfiguration('enable_motion').perform(context)
    target_force_n = LaunchConfiguration('target_force_n').perform(context)
    start_sam_service = LaunchConfiguration(
        'start_sam_service').perform(context)
    task_profile = LaunchConfiguration('task_profile').perform(context)

    adaptive_share = get_package_share_directory(
        'dual_nero_adaptive_grasp')
    flow_share = get_package_share_directory('dual_nero_pick_flow')
    adaptive_launch = os.path.join(
        adaptive_share, 'launch', 'adaptive_grasp.launch.py')
    adaptive_params, flow_params, sam_detector_params = resolve_task_profile(
        flow_share, task_profile)
    sam_service_script = os.path.join(
        flow_share, 'scripts', 'sam_service.py')

    adaptive_arguments = {
        'side': side,
        'dry_run': dry_run,
        'enable_motion': enable_motion,
        'params_file': str(adaptive_params),
        'target_force_n': target_force_n,
    }
    adaptive = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(adaptive_launch),
        launch_arguments=adaptive_arguments.items(),
    )
    actions = [adaptive]

    if start_sam_service.strip().lower() in {'1', 'true', 'yes', 'on'}:
        actions.append(ExecuteProcess(
            cmd=[
                LaunchConfiguration('sam_python').perform(context),
                sam_service_script,
                '--host', '127.0.0.1',
                '--port', '8765',
                '--backend',
                LaunchConfiguration('sam_backend').perform(context),
                '--model-id',
                LaunchConfiguration('sam_model_id').perform(context),
                '--mask-selection',
                LaunchConfiguration('sam_mask_selection').perform(context),
                '--device', LaunchConfiguration('sam_device').perform(context),
                '--threads', LaunchConfiguration('sam_threads').perform(context),
            ],
            output='screen',
        ))

    actions.append(Node(
        package='dual_nero_pick_flow',
        executable='sam_object_detector',
        name='sam_object_detector',
        output='screen',
        parameters=[str(sam_detector_params)],
    ))
    actions.append(Node(
        package='dual_nero_pick_flow',
        executable='pick_flow_node',
        name='dual_nero_pick_flow',
        output='screen',
        parameters=[
            str(flow_params),
            {
                'side': side,
                'dry_run': (
                    dry_run.strip().lower() in {'1', 'true', 'yes', 'on'}),
                'enable_motion': (
                    enable_motion.strip().lower() in {'1', 'true', 'yes', 'on'}),
                'task_profile': task_profile,
            },
        ],
    ))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'task_profile', default_value='paper_tube',
            description=(
                'Task parameter profile: paper_tube or current. '
                'Switch only while the pick flow is idle.')),
        DeclareLaunchArgument('side', default_value='right'),
        DeclareLaunchArgument('dry_run', default_value='true'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument(
            'target_force_n', default_value='',
            description=(
                'Optional target-force override. Empty uses the selected '
                'task profile value.')),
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
            'sam_backend', default_value='sam2',
            description='SAM backend: sam2, sam, or auto'),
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
        OpaqueFunction(function=_launch_setup),
    ])
