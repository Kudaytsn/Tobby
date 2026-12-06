"""Start the guide dog: Waveshare's robot base + our nodes.

    ros2 launch guide_dog_bringup guide_dog.launch.py              # everything
    ros2 launch guide_dog_bringup guide_dog.launch.py robot:=false # our nodes only
    ros2 launch guide_dog_bringup guide_dog.launch.py sign_reader:=false camera:=false

Learned course (teach / follow): route.launch.py, which includes this file.

The fake handle needs its own terminal (it reads keys):
    ros2 run pace_control handle_keyboard
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap

SWITCHES = {
    'robot': 'Waveshare base: ESP32 driver, lidar, odometry (ugv_bringup)',
    'camera': 'pan-tilt USB camera -> /image_raw',
    'sign_reader': 'OCR sign reading with gimbal scan (Y button)',
    'speaker': 'Piper TTS on the USB speaker',
    'pace_control': 'speed limits from lidar + handle',
    'guide_nav': 'named destinations -> Nav2 (needs Nav2 running to do anything)',
    'joystick': 'Waveshare gamepad teleop (ugv_tools teleop_twist_joy)',
}


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('guide_dog_bringup'), 'config')
    on = lambda name: IfCondition(LaunchConfiguration(name))  # noqa: E731

    actions = [DeclareLaunchArgument(name, default_value='true', description=desc)
               for name, desc in SWITCHES.items()]

    ugv_launch = os.path.join(get_package_share_directory('ugv_bringup'), 'launch',
                              'bringup_lidar.launch.py')
    # Waveshare's bringup also runs a joint_state_publisher (namespace ugv) that sends
    # "gimbal straight ahead" 10x a second on /ugv/joint_states, the topic ugv_driver
    # turns into gimbal commands: it overrides sign_reader, the gimbal never moves.
    # Rename ITS topic (and robot_state_publisher's, which reads it) to
    # /ugv/joint_states_urdf. The relative name only matches nodes in namespace ugv,
    # so ugv_driver (no namespace) keeps listening on /ugv/joint_states = sign_reader.
    actions.append(GroupAction([
        SetRemap(src='joint_states', dst='joint_states_urdf'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ugv_launch),
            launch_arguments={'use_rviz': 'false'}.items()),
    ], condition=on('robot')))

    # Joystick. With pace_control on, its /cmd_vel is renamed to /cmd_vel_joy and
    # pace_control passes it on to the wheels with the obstacle brake applied.
    joy_launch = os.path.join(get_package_share_directory('ugv_tools'), 'launch',
                              'teleop_twist_joy.launch.py')
    both = lambda want_pace: IfCondition(PythonExpression([  # noqa: E731
        "'", LaunchConfiguration('joystick'), "' == 'true' and '",
        LaunchConfiguration('pace_control'), "' == ", "'true'" if want_pace else "'false'"]))
    actions.append(GroupAction([
        SetRemap(src='/cmd_vel', dst='/cmd_vel_joy'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(joy_launch)),
    ], condition=both(True)))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joy_launch), condition=both(False)))

    actions += [
        # 4 Hz: sign_reader looks at 2/s, and each 1280x720 frame costs CPU to pass around
        Node(package='sign_reader', executable='camera', name='camera', output='screen',
             parameters=[{'publish_rate': 4.0}], condition=on('camera')),
        Node(package='sign_reader', executable='sign_reader', name='sign_reader', output='screen',
             parameters=[os.path.join(cfg, 'sign_reader.yaml')], condition=on('sign_reader')),
        Node(package='speaker', executable='speaker', name='speaker', output='screen',
             parameters=[os.path.join(cfg, 'speaker.yaml')], condition=on('speaker')),
        Node(package='pace_control', executable='pace_control', name='pace_control',
             output='screen', parameters=[os.path.join(cfg, 'pace_control.yaml')],
             condition=on('pace_control')),
        Node(package='guide_nav', executable='guide_nav', name='guide_nav', output='screen',
             condition=on('guide_nav')),
    ]
    return LaunchDescription(actions)
