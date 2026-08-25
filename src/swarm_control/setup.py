import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'swarm_control'

setup(
    name=package_name,
    version='1.0.0',
    packages=['swarm_control'],
    package_dir={'': 'src'} if os.path.exists('src') else {'': '.'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('lib', package_name), ['swarm_control/swarm_controller_node.py', 'swarm_control/swarm_controller_node']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Bhanu Vignesh Naidu Ganeshna',
    maintainer_email='bhanu@dit.edu',
    description='Multi-Robot Swarm and Dynamic Formation Control System for TurtleBot3',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'swarm_controller_node = swarm_control.swarm_controller_node:main'
        ],
    },
)
