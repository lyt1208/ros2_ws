from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'my_voice_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
    (os.path.join('share', package_name, 'launch'),
        glob('launch/*.py')),

    (os.path.join('share', package_name, 'config'),
        glob('config/*.yaml')),

    (os.path.join('share', package_name, 'maps'),
        glob('maps/*')),

    (os.path.join('share', package_name, 'rviz'),
        glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lyt',
    maintainer_email='lyt@todo.todo',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'path_recorder = my_voice_controller.path_recorder_node:main',
        'voice_control_node = my_voice_controller.voice_control_node:main',
        'object_search_node = my_voice_controller.object_search_node:main',
        ],
    },
)
