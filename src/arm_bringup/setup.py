from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'arm_bringup'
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
        (os.path.join(share, 'srdf'), glob('srdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics MSc',
    maintainer_email='student@example.com',
    description='UR5e station bringup.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pick_place_server = arm_bringup.pick_place_server:main',
            'start_controllers = arm_bringup.start_controllers:main',
            'calibrate_camera = arm_bringup.calibrate_camera:main',
        ],
    },
)
