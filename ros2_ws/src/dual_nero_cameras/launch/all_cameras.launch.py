from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


LEFT_SERIAL = '260522270991'
RIGHT_SERIAL = '261122272091'
SCENE_SERIAL = '263422075415'
CAMERA_FPS = 30
COLOR_PROFILE = f'640,480,{CAMERA_FPS}'
DEPTH_PROFILE = f'640,480,{CAMERA_FPS}'


def _bool_value(name: str) -> ParameterValue:
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def _int_value(name: str) -> ParameterValue:
    return ParameterValue(LaunchConfiguration(name), value_type=int)


def _camera_node(camera_name: str, serial_no: str,
                 color_profile: str, depth_profile: str,
                 enable_depth, color_format: str,
                 ae_parameters: dict) -> Node:
    parameters = {
        'camera_name': camera_name,
        'serial_no': serial_no,
        'enable_color': True,
        'enable_depth': enable_depth,
        'enable_sync': False,
        'enable_infra': False,
        'enable_infra1': False,
        'enable_infra2': False,
        'depth_module.depth_profile': depth_profile,
        'depth_module.color_profile': depth_profile,
        'depth_module.color_format': color_format,
        'rgb_camera.color_profile': color_profile,
        'rgb_camera.color_format': color_format,
        'align_depth.enable': enable_depth,
        'pointcloud.enable': False,
        'wait_for_device_timeout': 10.0,
        'reconnect_timeout': 3.0,
    }
    parameters.update(ae_parameters)
    return Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace='/',
        name=camera_name,
        output='screen',
        parameters=[parameters],
    )


def _launch_setup(context, *args, **kwargs):
    enable_scene_depth = _bool_value('enable_scene_depth')
    enable_wrist_depth = _bool_value('enable_wrist_depth')
    scene_color_profile = LaunchConfiguration('scene_color_profile')

    scene_ae_parameters = {
        # D435 RGB sensor: ROI is exposed by the wrapper but rejected by this
        # firmware, so only enable the options that the sensor accepts.
        'rgb_camera.enable_auto_exposure': _bool_value('scene_auto_exposure'),
        'rgb_camera.auto_exposure_priority': _bool_value(
            'scene_auto_exposure_priority'),
        'rgb_camera.power_line_frequency': _int_value(
            'scene_power_line_frequency'),
    }

    wrist_ae_parameters = {
        # D405 color and depth share the Stereo Module. These options therefore
        # affect both the wrist color image and depth quality.
        'depth_module.enable_auto_exposure': _bool_value('wrist_auto_exposure'),
        'depth_module.auto_exposure_limit_toggle': _bool_value(
            'wrist_auto_exposure_limit_toggle'),
        'depth_module.auto_exposure_limit': _int_value(
            'wrist_auto_exposure_limit'),
        'depth_module.auto_gain_limit_toggle': _bool_value(
            'wrist_auto_gain_limit_toggle'),
        'depth_module.auto_gain_limit': _int_value(
            'wrist_auto_gain_limit'),
        'depth_module.power_line_frequency': _int_value(
            'wrist_power_line_frequency'),
    }
    color_relay = Node(
        package='dual_nero_camera_relay',
        executable='color_jpeg_relay',
        name='color_jpeg_relay',
        output='screen',
        parameters=[{
            'scene_input': '/camera_scene/color/image_raw',
            'scene_output': '/camera_scene/color/image_raw/compressed',
            'left_wrist_input': '/camera_left_wrist/color/image_raw',
            'left_wrist_output': '/camera_left_wrist/color/image_raw/compressed',
            'right_wrist_input': '/camera_right_wrist/color/image_raw',
            'right_wrist_output': '/camera_right_wrist/color/image_raw/compressed',
            'jpeg_quality': 78,
        }],
    )

    return [
        _camera_node(
            'camera_scene', SCENE_SERIAL,
            color_profile=scene_color_profile,
            depth_profile=DEPTH_PROFILE,
            enable_depth=enable_scene_depth,
            color_format='YUYV',
            ae_parameters=scene_ae_parameters),
        _camera_node(
            'camera_left_wrist', LEFT_SERIAL,
            color_profile=COLOR_PROFILE,
            depth_profile=DEPTH_PROFILE,
            enable_depth=enable_wrist_depth,
            color_format='RGB8',
            ae_parameters=wrist_ae_parameters),
        _camera_node(
            'camera_right_wrist', RIGHT_SERIAL,
            color_profile=COLOR_PROFILE,
            depth_profile=DEPTH_PROFILE,
            enable_depth=enable_wrist_depth,
            color_format='RGB8',
            ae_parameters=wrist_ae_parameters),
        color_relay,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'scene_color_profile', default_value=COLOR_PROFILE,
            description='D435 RGB profile, e.g. 640,480,30 or 1280,720,30'),
        DeclareLaunchArgument(
            'enable_scene_depth', default_value='false',
            description='Enable Scene depth. Keep false for stable 30 FPS color; '
                        'the D435 drops color frames when Color and Depth run '
                        'together at 30 FPS.'),
        DeclareLaunchArgument(
            'enable_wrist_depth', default_value='true',
            description='Enable the two D405 wrist depth streams at 30 FPS. '
                        'Disabled by default because the LeRobot/VLA path uses '
                        'RGB only.'),
        DeclareLaunchArgument(
            'scene_auto_exposure', default_value='true',
            description='Enable the D435 RGB sensor built-in auto exposure.'),
        DeclareLaunchArgument(
            'scene_auto_exposure_priority', default_value='false',
            description='Allow D435 auto exposure to vary frame rate. Keep false '
                        'for fixed-rate recording.'),
        DeclareLaunchArgument(
            'scene_power_line_frequency', default_value='1',
            description='D435 power-line frequency: 0 disabled, 1=50 Hz, '
                        '2=60 Hz, 3=auto.'),
        DeclareLaunchArgument(
            'wrist_auto_exposure', default_value='true',
            description='Enable D405 Stereo Module built-in auto exposure.'),
        DeclareLaunchArgument(
            'wrist_auto_exposure_limit_toggle', default_value='true',
            description='Enable the D405 auto-exposure maximum.'),
        DeclareLaunchArgument(
            'wrist_auto_exposure_limit', default_value='10000',
            description='D405 auto-exposure maximum in microseconds. Applied '
                        'before streaming starts.'),
        DeclareLaunchArgument(
            'wrist_auto_gain_limit_toggle', default_value='true',
            description='Enable the D405 auto-gain maximum.'),
        DeclareLaunchArgument(
            'wrist_auto_gain_limit', default_value='32',
            description='D405 auto-gain maximum (sensor range 16-248).'),
        DeclareLaunchArgument(
            'wrist_power_line_frequency', default_value='1',
            description='D405 power-line frequency: 0 disabled, 1=50 Hz, '
                        '2=60 Hz, 3=auto.'),
        OpaqueFunction(function=_launch_setup),
    ])
