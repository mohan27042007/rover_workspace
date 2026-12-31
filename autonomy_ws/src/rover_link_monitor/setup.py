import os
from glob import glob
from setuptools import setup

package_name = 'rover_link_monitor'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Receiver-side checks for the camera Pi link',
    license='MIT',
    entry_points={
        'console_scripts': [
            'link_monitor = rover_link_monitor.link_monitor:main',
        ],
    },
)
