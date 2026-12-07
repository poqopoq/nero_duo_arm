from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PORT = ('/dev/serial/by-id/'
        'usb-ZQWL-CANFD_ZQWL-CANFD_6A649697220A-if00')


def generate_launch_description():
    transport = LaunchConfiguration('transport')
    port = LaunchConfiguration('port')
    can_interface = LaunchConfiguration('can_interface')
    allow_motion = LaunchConfiguration('allow_motion')
    enable_motor = LaunchConfiguration('enable_motor')
    can_fd = LaunchConfiguration('can_fd')
    brs = LaunchConfiguration('brs')
    goal_timeout = LaunchConfiguration('goal_timeout_sec')
    feedback_timeout = LaunchConfiguration('feedback_timeout_sec')
    auto_reconnect = LaunchConfiguration('auto_reconnect')
    reconnect_interval = LaunchConfiguration('reconnect_interval_sec')
    reconnect_failure_threshold = LaunchConfiguration(
        'reconnect_failure_threshold')
    latch_motion_timeout = LaunchConfiguration('latch_motion_timeout')
    cancel_stops_motion = LaunchConfiguration('cancel_stops_motion')
    motion_speed_percent = LaunchConfiguration('motion_speed_percent')
    motion_force_percent = LaunchConfiguration('motion_force_percent')
    motion_acceleration_percent = LaunchConfiguration(
        'motion_acceleration_percent')
    motion_deceleration_percent = LaunchConfiguration(
        'motion_deceleration_percent')
    position_tolerance = LaunchConfiguration('position_tolerance')
    command_max = LaunchConfiguration('command_max')
    publish_tactile = LaunchConfiguration('publish_tactile')
    tactile_rate = LaunchConfiguration('tactile_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'transport', default_value='zqwl',
            description='CAN adapter backend: zqwl or socketcan'),
        DeclareLaunchArgument(
            'port', default_value=PORT,
            description='ZQWL CAN-FD adapter serial device'),
        DeclareLaunchArgument(
            'can_interface', default_value='can0',
            description='SocketCAN interface used when transport=socketcan'),
        DeclareLaunchArgument(
            'allow_motion', default_value='false',
            description='Allow OmniPicker 3 motion commands'),
        DeclareLaunchArgument(
            'enable_motor', default_value='false',
            description='Mark the OP3 command stream enabled at startup'),
        DeclareLaunchArgument(
            'can_fd', default_value='true',
            description='Use CAN-FD frames (OmniPicker 3 CAN data phase)'),
        DeclareLaunchArgument(
            'brs', default_value='true',
            description='Set BRS for the 5 Mbps CAN-FD data phase'),
        DeclareLaunchArgument(
            'goal_timeout_sec', default_value='10.0',
            description='Maximum time for one gripper motion command'),
        DeclareLaunchArgument(
            'feedback_timeout_sec', default_value='1.0',
            description='Maximum upstream status age during motion'),
        DeclareLaunchArgument(
            'auto_reconnect', default_value='true',
            description='Reopen the CAN transport after USB re-enumeration'),
        DeclareLaunchArgument(
            'reconnect_interval_sec', default_value='2.0',
            description='Delay between automatic reconnect attempts'),
        DeclareLaunchArgument(
            'reconnect_failure_threshold', default_value='2',
            description='Consecutive I/O errors before reconnecting'),
        DeclareLaunchArgument(
            'latch_motion_timeout', default_value='true',
            description='Latch a fault when feedback is lost during motion'),
        DeclareLaunchArgument(
            'cancel_stops_motion', default_value='true',
            description='Stop the OP3 command stream when a goal is canceled'),
        DeclareLaunchArgument(
            'motion_speed_percent', default_value='50',
            description='OP3 velocity byte as a percentage of maximum'),
        DeclareLaunchArgument(
            'motion_force_percent', default_value='100',
            description='OP3 force/torque byte as a percentage of maximum'),
        DeclareLaunchArgument(
            'motion_acceleration_percent', default_value='100',
            description='OP3 acceleration byte as a percentage of maximum'),
        DeclareLaunchArgument(
            'motion_deceleration_percent', default_value='100',
            description='OP3 deceleration byte as a percentage of maximum'),
        DeclareLaunchArgument(
            'position_tolerance', default_value='8',
            description='ROS position counts (0..1000) treated as at target'),
        DeclareLaunchArgument(
            'command_max', default_value='1000',
            description='Maximum closing command; 0 is open and 1000 is closed'),
        DeclareLaunchArgument(
            'publish_tactile', default_value='true',
            description='Read OP3 register 0x06 and publish fingertip data'),
        DeclareLaunchArgument(
            'tactile_rate', default_value='1000.0',
            description='Tactile register polling rate in Hz'),
        Node(
            package='dual_nero_control',
            executable='right_gripper_node',
            name='right_gripper_node',
            output='screen',
            parameters=[{
                'transport': transport,
                'port': port,
                'can_interface': can_interface,
                'allow_motion': ParameterValue(allow_motion, value_type=bool),
                'enable_motor_on_start': ParameterValue(
                    enable_motor, value_type=bool),
                'can_fd': ParameterValue(can_fd, value_type=bool),
                'brs': ParameterValue(brs, value_type=bool),
                'joint_name': 'right_op3_joint1',
                'bitrate': 1_000_000,
                'data_bitrate': 5_000_000,
                'parallel_gripper_width_mm': 120.0,
                'feedback_rate': 20.0,
                'publish_tactile': ParameterValue(
                    publish_tactile, value_type=bool),
                'tactile_rate': ParameterValue(
                    tactile_rate, value_type=float),
                'tactile_topic_face_a': '/right_gripper/tactile/a',
                'tactile_topic_face_b': '/right_gripper/tactile/b',
                'tactile_raw_topic_face_a': '/right_gripper/tactile/a/raw',
                'tactile_raw_topic_face_b': '/right_gripper/tactile/b/raw',
                'tactile_frame_id_face_a': 'right_gripper_tactile_a',
                'tactile_frame_id_face_b': 'right_gripper_tactile_b',
                'position_tolerance': ParameterValue(
                    position_tolerance, value_type=int),
                'command_max': ParameterValue(command_max, value_type=int),
                'motion_speed_percent': ParameterValue(
                    motion_speed_percent, value_type=int),
                'motion_force_percent': ParameterValue(
                    motion_force_percent, value_type=int),
                'motion_acceleration_percent': ParameterValue(
                    motion_acceleration_percent, value_type=int),
                'motion_deceleration_percent': ParameterValue(
                    motion_deceleration_percent, value_type=int),
                'goal_timeout_sec': ParameterValue(
                    goal_timeout, value_type=float),
                'feedback_timeout_sec': ParameterValue(
                    feedback_timeout, value_type=float),
                'auto_reconnect': ParameterValue(
                    auto_reconnect, value_type=bool),
                'reconnect_interval_sec': ParameterValue(
                    reconnect_interval, value_type=float),
                'reconnect_failure_threshold': ParameterValue(
                    reconnect_failure_threshold, value_type=int),
                'latch_motion_timeout': ParameterValue(
                    latch_motion_timeout, value_type=bool),
                'cancel_stops_motion': ParameterValue(
                    cancel_stops_motion, value_type=bool),
            }],
        ),
    ])
