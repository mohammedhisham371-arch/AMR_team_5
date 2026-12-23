from setuptools import find_packages, setup

package_name = 'amr_perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohammed-hisham',
    maintainer_email='mohammed-hisham@todo.todo',
    description='Perception nodes (lane detector, obstacle detector) of the MCT443s autonomous mobile robot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    # The "phone book": the name you type after "ros2 run amr_perception ..."
    #                   = which file and which function to start
    entry_points={
        'console_scripts': [
            'lane_detector = amr_perception.lane_detector:main',
            'obstacle_detector = amr_perception.obstacle_detector:main',
        ],
    },
)
