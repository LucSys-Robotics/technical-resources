from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'nav2_gps_waypoint_follower'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/nav2_gps_waypoint_follower']), ('share/nav2_gps_waypoint_follower', ['NOTICE.md', 'README.md', 'package.xml']), ('share/nav2_gps_waypoint_follower/config', ['config/demo_waypoints.yaml', 'config/dual_ekf_navsat_params.yaml', 'config/gps_wpf_demo.mvc', 'config/nav2_no_map_params.yaml']), ('share/nav2_gps_waypoint_follower/launch', ['launch/dual_ekf_navsat.launch.py', 'launch/gazebo_gps_world.launch.py', 'launch/gps_waypoint_follower.launch.py', 'launch/gps_waypoint_logger.launch.py', 'launch/mapviz.launch.py', 'launch/wheeltec_sensors.launch.py'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='pedro.gonzalez@eia.edu.co',
    description='Demo package for following GPS waypoints with nav2',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'logged_waypoint_follower = nav2_gps_waypoint_follower.logged_waypoint_follower:main',
            'interactive_waypoint_follower = nav2_gps_waypoint_follower.interactive_waypoint_follower:main',
            'gps_waypoint_logger = nav2_gps_waypoint_follower.gps_waypoint_logger:main',
        ],
    },
)
