import os
from glob import glob
from setuptools import setup

package_name = 'robot_3r_diff_kinematics'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TP3 cinematique differentielle et singularites du bras 3R',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'verify_jacobian = robot_3r_diff_kinematics.verify_jacobian:main',
            'interactive_node = robot_3r_diff_kinematics.interactive_node:main',
        ],
    },
)