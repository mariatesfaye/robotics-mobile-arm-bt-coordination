from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'mission_bt'
share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.py')),
        (os.path.join(share, 'trees'), glob('trees/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics MSc',
    maintainer_email='student@example.com',
    description='BT mission executor.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'bt_executor = mission_bt.executor:main',
            'load_tree_v4 = mission_bt.load_tree_v4:main',
        ],
    },
)
