import os
from glob import glob
from setuptools import setup

package_name = 'rover_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Autonomous SLAM + Nav2 for a 4WD skid-steer rover (RPi4 + RPLidar + ESP32 + BTS7960)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'esp32_bridge = rover_autonomy.esp32_bridge:main',
            'frontier_explorer = rover_autonomy.frontier_explorer:main',
            'arena_frame = rover_autonomy.arena_frame:main',
            'arena_filter = rover_autonomy.arena_filter:main',
            'gyro_bias = rover_autonomy.gyro_bias:main',
            'travel_mission = rover_autonomy.travel_mission:main',
            'tip_guard = rover_autonomy.tip_guard:main',
        ],
    },
)
