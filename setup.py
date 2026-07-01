from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'path_planner_follower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py')),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='',
    maintainer_email='',
    description=(
        'Waypoint sorting, spline path generation, and multiple path-following '
        'controllers for ROS 2.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'follow_the_carrot = path_planner_follower.follow_the_carrot:main',
            'pid_controller = path_planner_follower.pid:main',
            'pure_pursuit = path_planner_follower.ppc_plan:main',
            'stanley_controller = path_planner_follower.stanley:main',
            'waypoint_sorter = path_planner_follower.wayp_sorter:main',
        ],
    },
)
