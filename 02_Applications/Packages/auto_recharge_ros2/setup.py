from setuptools import setup

package_name = 'auto_recharge_ros2'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/auto_recharge_ros2']), ('share/auto_recharge_ros2', ['Charger_Position.json', 'NOTICE.md', 'README.md', 'package.xml', 'robot_info.yaml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LucSys Robotics',
    maintainer_email='info@lucsysrobotics.com',
    description='ROS 2 automatic charging integration',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "auto_recharge = auto_recharge_ros2.auto_recharger:main"
        ],
    },
)
