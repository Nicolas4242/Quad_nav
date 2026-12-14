from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'quadruped_behaviors'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='csablev2',
    maintainer_email='csablev2@todo.todo',
    description='Comportements du quadrupède à partir des capteurs (IMU, LiDAR, caméra).',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_monitor = quadruped_behaviors.imu_monitor:main',
            'obstacle_stop = quadruped_behaviors.obstacle_stop:main',
            'object_detector = quadruped_behaviors.object_detector:main',
            'slam_mapper = quadruped_behaviors.slam_mapper:main',
        ],
    },
)
