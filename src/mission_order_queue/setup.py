from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'mission_order_queue'
share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics MSc',
    maintainer_email='student@example.com',
    description='Order queue.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'order_queue = mission_order_queue.order_queue:main',
            'submit_order = mission_order_queue.submit_order:main',
            'orchestrator = mission_order_queue.orchestrator:main',
            'station_mutex = mission_order_queue.station_mutex:main',
        ],
    },
)
