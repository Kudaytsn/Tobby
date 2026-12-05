"""Teach-and-repeat: learn a course once, then drive it by itself.

    ros2 launch guide_dog_bringup route.launch.py mode:=teach  route:=demo
    ros2 launch guide_dog_bringup route.launch.py mode:=record route:=demo
    ros2 launch guide_dog_bringup route.launch.py mode:=follow route:=demo

  teach   joystick + slam_gmapping (builds the map) + route recorder.
          Before Ctrl-C: `ros.sh save demo` writes the map.
  record  joystick + AMCL in the saved map + route recorder (new path, same map)
  follow  AMCL in the saved map + route follower (gamepad A = start / pause)

Everything of guide_dog.launch.py runs too (robot base, joystick, brake, speech,
sign reading); its switches work here as well, e.g. camera:=false sign_reader:=false.
Files: <routes_dir>/<route>/map.yaml + map.pgm + path.yaml. Steps: docs/ROUTE.md
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('teach', 'record', 'follow'):
        raise RuntimeError(f"mode:={mode}? use teach, record or follow")
    folder = os.path.join(LaunchConfiguration('routes_dir').perform(context),
                          LaunchConfiguration('route').perform(context))
    os.makedirs(folder, exist_ok=True)
    map_yaml = os.path.join(folder, 'map.yaml')
    path_yaml = os.path.join(folder, 'path.yaml')
    share = get_package_share_directory('guide_dog_bringup')
    cfg = os.path.join(share, 'config')

    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'guide_dog.launch.py')),
        launch_arguments={'guide_nav': 'false'}.items())]

    if mode == 'teach':
        # Same node Waveshare's ugv_slam gmapping.launch.py starts: /scan + odom -> /map, TF map->odom
        actions.append(Node(package='slam_gmapping', executable='slam_gmapping',
                            output='screen', parameters=[{'use_sim_time': False}]))
    else:
        if not os.path.exists(map_yaml):
            raise RuntimeError(f'No map at {map_yaml}. Teach first:  ros.sh teach, then ros.sh save')
        if mode == 'follow' and not os.path.exists(path_yaml):
            raise RuntimeError(f'No route at {path_yaml}. Teach or record first.')
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 output='screen', parameters=[{'yaml_filename': map_yaml}]),
            Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                 parameters=[os.path.join(cfg, 'amcl.yaml')]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl']}]),
        ]

    # Every run begins on the START mark: teaching makes it the map's (0, 0, facing +x).
    init = {'teach': 'none', 'record': 'origin', 'follow': 'start'}[mode]
    actions.append(Node(
        package='guide_nav', executable='route', name='route', output='screen',
        parameters=[os.path.join(cfg, 'route.yaml'),
                    {'mode': 'follow' if mode == 'follow' else 'record',
                     'route_file': path_yaml, 'init_pose': init}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='follow', description='teach | record | follow'),
        DeclareLaunchArgument('route', default_value='demo', description='name of the course'),
        DeclareLaunchArgument('routes_dir', default_value='/home/ws/doggy_ws/routes'),
        OpaqueFunction(function=setup),
    ])
