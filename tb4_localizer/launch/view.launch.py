"""Laptop: your map + RViz with up to five robots. Every robot must run its own localizer.

  ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML>
  ros2 launch tb4_localizer view.launch.py map_yaml:=<MAP_YAML> robots:=robot1,robot2

The five "2D Pose Estimate" buttons in the RViz toolbar belong, from left to right, to the robots in the order
of `robots`.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

COLORS = ['230; 60; 60', '40; 130; 230', '30; 170; 90', '240; 140; 30', '150; 80; 200']   # as viewer.py


def topic(value, latched=False):
    return {'Value': value, 'Depth': 5, 'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable',
            'Durability Policy': 'Transient Local' if latched else 'Volatile'}


def rviz_config(robots):
    displays = [{'Class': 'rviz_default_plugins/Map', 'Name': 'Map', 'Enabled': True,
                 'Topic': topic('/map', latched=True)},
                {'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Robots', 'Enabled': True,
                 'Topic': topic('/viewer/robots')}]
    for i, r in enumerate(robots):
        displays.append({'Class': 'rviz_default_plugins/PointCloud2', 'Name': f'Scan {r}', 'Enabled': True,
                         'Topic': topic(f'/viewer/{r}/scan'), 'Color Transformer': 'FlatColor',
                         'Color': COLORS[i % len(COLORS)], 'Style': 'Points', 'Size (Pixels)': 4})
    tools = [{'Class': 'rviz_default_plugins/MoveCamera'}, {'Class': 'rviz_default_plugins/Measure'}]
    tools += [{'Class': 'rviz_default_plugins/SetInitialPose', 'Topic': topic(f'/{r}/initialpose')}
              for r in robots]
    return {'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
            'Visualization Manager': {
                'Class': '', 'Global Options': {'Fixed Frame': 'map', 'Background Color': '48; 48; 48'},
                'Displays': displays, 'Tools': tools,
                'Views': {'Current': {'Class': 'rviz_default_plugins/TopDownOrtho', 'Scale': 80,
                                      'Name': 'Current View'}}},
            'Window Geometry': {'Width': 1300, 'Height': 900}}


def nodes(context):
    def lc(name):
        return LaunchConfiguration(name).perform(context)

    map_yaml = os.path.abspath(os.path.expanduser(lc('map_yaml')))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'map_yaml not found: {map_yaml}')
    robots = [r.strip().strip('/') for r in lc('robots').split(',') if r.strip()]
    with tempfile.NamedTemporaryFile('w', suffix='.rviz', delete=False) as f:
        yaml.safe_dump(rviz_config(robots), f)
    params = [{'robots': robots}] + ([os.path.expanduser(lc('params'))] if lc('params') else [])
    return [
        Node(package='nav2_map_server', executable='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen', parameters=[{'autostart': True, 'node_names': ['map_server']}]),
        Node(package='tb4_localizer', executable='viewer', output='screen', parameters=params),
        Node(package='rviz2', executable='rviz2', arguments=['-d', f.name]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_yaml', description='the same map the localizers use'),
        DeclareLaunchArgument('robots', default_value='robot1,robot2,robot3,robot4,robot5'),
        DeclareLaunchArgument('params', default_value=os.path.join(
                                  get_package_share_directory('tb4_localizer'), 'config', 'robots.yaml'),
                              description='yaml with range_correction.<ns> of the robots'),
        OpaqueFunction(function=nodes),
    ])
