import os
from glob import glob
from setuptools import setup

package_name = 'rover_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         [f for f in glob('config/*') if os.path.isfile(f)]),
        (os.path.join('share', package_name, 'config', 'chrony'), glob('config/chrony/*.conf')),
        (os.path.join('share', package_name, 'config', 'netplan'), glob('config/netplan/*.yaml')),
        (os.path.join('share', package_name, 'config', 'sysctl'), glob('config/sysctl/*.conf')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Camera-Pi side: D435i driver settings and depth-to-obstacle clouds',
    license='MIT',
    entry_points={
        'console_scripts': [
            'depth_obstacles = rover_camera.depth_obstacles:main',
            'calibrate_floor = rover_camera.calibrate_floor:main',
            'rear_camera = rover_camera.rear_camera:main',
            'ground_flow = rover_camera.ground_flow:main',
        ],
    },
)
