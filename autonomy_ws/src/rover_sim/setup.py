import os
from glob import glob
from setuptools import setup

package_name = 'rover_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Gazebo simulation of the Shaastra 2027 CAT arena and this rover',
    license='MIT',
    entry_points={
        'console_scripts': [
            'arena_markers = rover_sim.arena_markers:main',
            'mission_judge = rover_sim.mission_judge:main',
            'clock_relay = rover_sim.clock_relay:main',
        ],
    },
)
