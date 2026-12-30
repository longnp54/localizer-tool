from glob import glob
from setuptools import find_packages, setup

package_name = 'tb4_localizer'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
    maintainer='TurtleBot user', maintainer_email='user@example.com',
    description='On-robot localizer: odometry + scan-to-map ICP + anchor EKF -> /<ns>/pose',
    license='Apache-2.0',
    entry_points={'console_scripts': ['localizer = tb4_localizer.localizer_node:main',
                                      'viewer = tb4_localizer.viewer:main']},
)
