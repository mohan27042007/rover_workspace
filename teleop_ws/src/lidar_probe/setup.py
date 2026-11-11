from setuptools import find_packages, setup

package_name = 'lidar_probe'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mohanarangan-t-r',
    maintainer_email='mail4mohan27@gmail.com',
    description='Lidar test tools: target_probe (hallway test) and crater_probe (sandbox test)',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'target_probe = lidar_probe.target_probe_node:main',
            'crater_probe = lidar_probe.crater_probe_node:main',
            'lidar_probe_study = lidar_probe.study:main',
        ],
    },
)
