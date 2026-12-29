from glob import glob

from setuptools import setup

name = 'indoor_slam'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*')),
        ('share/' + name + '/config', glob('config/*')),
        ('share/' + name + '/rviz', glob('rviz/*')),
        ('share/' + name + '/worlds', glob('worlds/*')),
        ('share/' + name + '/models/iris_lidar', glob('models/iris_lidar/*')),
    ],
    install_requires=['setuptools'],
    maintainer='Sidharth Mohan Nair',
    license='MIT',
    entry_points={'console_scripts': [
        'flat_scan = indoor_slam.flat_scan:main',
        'slam_to_ardupilot = indoor_slam.slam_to_ardupilot:main',
        'land_if_silent = indoor_slam.land_if_silent:main',
        'fly_indoor = indoor_slam.fly_indoor:main',
    ]},
)
