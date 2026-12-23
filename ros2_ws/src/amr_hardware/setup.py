import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohammed-hisham',
    maintainer_email='mohammed-hisham@todo.todo',
    description='Real-robot drivers of the MCT443s AMR: ESP32 bridge, ultrasonic sensors, camera',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'base_bridge = amr_hardware.base_bridge:main',
            'ultrasonic_node = amr_hardware.ultrasonic_node:main',   # Task 2
        ],
    },
)
