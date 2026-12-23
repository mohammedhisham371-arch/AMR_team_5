import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'amr_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # NEW 3.3: copy the launch files and the yaml settings into install/
        # (the "waiter" for a PYTHON package lives here, not in CMakeLists.txt)
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohammed-hisham',
    maintainer_email='mohammed-hisham@todo.todo',
    description='Driving nodes (lane following, mission) of the MCT443s autonomous mobile robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lane_follower = amr_control.lane_follower:main',
            'mission = amr_control.mission:main',          # NEW 6: Task 2 brain
            'dashboard = amr_control.dashboard:main',      # NEW: one window with everything
        ],
    },
)
