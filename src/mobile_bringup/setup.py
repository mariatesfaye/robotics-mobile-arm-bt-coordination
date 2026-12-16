from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'mobile_bringup'
share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.py')),
        (os.path.join(share, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics MSc',
    maintainer_email='student@example.com',
    description='Mobile Nav2 and dock bringup.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'named_pose_server = mobile_bringup.named_pose_server:main',
            'dock_server = mobile_bringup.dock_server:main',
            'simple_pose_controller = mobile_bringup.simple_pose_controller:main',
            'odom_tf_broadcaster = mobile_bringup.odom_tf_broadcaster:main',
            'world_pose_odom = mobile_bringup.world_pose_odom:main',
        ],
    },
)
