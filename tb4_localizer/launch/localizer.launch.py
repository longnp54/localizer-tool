"""Localizer of one robot (start it on the robot or on a laptop):

  ros2 launch tb4_localizer localizer.launch.py map_yaml:=$HOME/maps/my_room.yaml namespace:=robot1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def lc(name):
        return LaunchConfiguration(name).perform(context)

    def floats(name):
        return [float(v) for v in lc(name).strip('[] ').split(',') if v.strip()]

    map_yaml = os.path.abspath(os.path.expanduser(lc('map_yaml')))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'map_yaml not found: {map_yaml} (build your own map: docs/02_mapping.md)')
    return [Node(package='tb4_localizer', executable='localizer', name='localizer',
                 namespace=lc('namespace'), output='screen',
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                 parameters=[lc('params'), {'map_yaml': map_yaml,
                                            'range_correction': floats('range_correction'),
                                            'initial_pose': floats('initial_pose') or [0.0]}])]


def generate_launch_description():
    share = get_package_share_directory('tb4_localizer')
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', description='YOUR map (.yaml written by map_saver_cli)'),
        DeclareLaunchArgument('namespace', default_value='', description='robot namespace, e.g. robot1'),
        DeclareLaunchArgument('range_correction', default_value='[0.0, 1.0, 0.0]',
                              description='[a, b, c]: true range = a + b r + c r^2'),
        DeclareLaunchArgument('initial_pose', default_value='[]',
                              description='[x, y, yaw] in the map (m, rad); [] = global search'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'localizer.yaml')),
        OpaqueFunction(function=nodes),
    ])
