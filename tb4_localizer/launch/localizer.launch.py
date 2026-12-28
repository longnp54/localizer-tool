"""On-robot localizer: ros2 launch tb4_localizer localizer.launch.py namespace:=robot1 \
    map_yaml:=/home/ubuntu/localizer_map/my_room.yaml range_correction:='[0.0, 0.9887, -0.00824]'"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    rc = [float(v) for v in lc('range_correction').strip('[] ').split(',')]
    init = [float(v) for v in lc('initial_pose').strip('[] ').split(',') if v.strip()] or [0.0]
    return [Node(package='tb4_localizer', executable='localizer', name='localizer',
                 namespace=lc('namespace'), output='screen',
                 parameters=[lc('params'), {'map_yaml': lc('map_yaml'), 'range_correction': rc,
                                            'initial_pose': init}])]


def generate_launch_description():
    share = get_package_share_directory('tb4_localizer')
    return LaunchDescription([
        DeclareLaunchArgument('namespace'),
        DeclareLaunchArgument('map_yaml'),
        DeclareLaunchArgument('range_correction', default_value='[0.0, 1.0, 0.0]'),
        DeclareLaunchArgument('initial_pose', default_value='[]'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'localizer.yaml')),
        OpaqueFunction(function=nodes),
    ])
