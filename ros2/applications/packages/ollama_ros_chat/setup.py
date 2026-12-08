from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'ollama_ros_chat'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/ollama_ros_chat']), ('share/ollama_ros_chat', ['LICENSE', 'NOTICE.md', 'README.md', 'package.xml']), ('share/ollama_ros_chat/config', ['config/ollama_params.yaml']), ('share/ollama_ros_chat/launch', ['launch/ollama_ros_chat.launch.py'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wheeltec',
    maintainer_email='wheeltec@todo.todo',
    description='TODO: ROS2 package for Ollama chat interface',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'topic_server = ollama_ros_chat.ollama_topic_server:main',
            'topic_client = ollama_ros_chat.ollama_topic_client:main',
            'chat_service = ollama_ros_chat.ollama_service:main',
            'chat_client = ollama_ros_chat.ollama_client:main',
        ],
    },
)
