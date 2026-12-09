from setuptools import setup, find_packages
import os
from glob import glob
package_name = 'largemodel'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[('share/ament_index/resource_index/packages', ['resource/largemodel']), ('share/largemodel', ['NOTICE.md', 'README.md', 'package.xml']), ('share/largemodel/config', ['config/map_mapping.yaml', 'config/model_config.yaml', 'config/param.yaml']), ('share/largemodel/launch', ['launch/largemodel_control.launch.py']), ('share/largemodel/resources_file', ['resources_file/qwen3-vl-2d.py'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='noah',
    maintainer_email='noah@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'model_service = largemodel.model_service:main',
            'action_service = largemodel.action_service:main'
        ],
    },
)
