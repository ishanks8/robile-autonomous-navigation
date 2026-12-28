import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navigation_planners'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include all launch files
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # Lab map used by the launch files
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vishv',
    maintainer_email='vishv@todo.todo',
    description='A* Global Planner and Potential Field Local Planner',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'a_star_node = navigation_planners.a_star_planner_node:main',
            'potential_field_node = navigation_planners.potential_field_node:main',
            'particle_filter_node = navigation_planners.particle_filter_node:main',
            'frontier_explorer_node = navigation_planners.frontier_explorer_node:main',
        ],
    },
)
