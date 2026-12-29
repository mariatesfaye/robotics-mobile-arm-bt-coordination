from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'sim_cell'
HERE = os.path.dirname(os.path.abspath(__file__))


def share_tree(root: str):
    entries = []
    share = os.path.join('share', package_name)
    abs_root = os.path.join(HERE, root)
    for path, _, filenames in os.walk(abs_root):
        if not filenames:
            continue
        rel_dir = os.path.relpath(path, HERE)
        dest = os.path.join(share, rel_dir)
        entries.append((dest, [os.path.join(rel_dir, f) for f in filenames]))
    return entries


share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.py')),
        (os.path.join(share, 'worlds'), glob('worlds/*')),
        (os.path.join(share, 'config'), glob('config/*')),
        (os.path.join(share, 'maps'), glob('maps/*')),
        (os.path.join(share, 'rviz'), glob('rviz/*')),
        *share_tree('models'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics MSc',
    maintainer_email='student@example.com',
    description='Gazebo Fortress cell for mobile-arm teamwork.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'oracle_tf_publisher = sim_cell.oracle_tf_publisher:main',
            'static_scene_tf = sim_cell.static_scene_tf:main',
            'part_attacher = sim_cell.part_attacher:main',
            'spawn_entity = sim_cell.spawn_entity:main',
            'scene_markers = sim_cell.scene_markers:main',
            'pedestrian = sim_cell.pedestrian:main',
        ],
    },
)
