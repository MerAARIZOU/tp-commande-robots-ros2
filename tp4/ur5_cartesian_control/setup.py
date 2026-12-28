import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ur5_cartesian_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Meriem L. AARIZOU',
    maintainer_email='meriem.aarizou@univ-mosta.dz',
    description='Controle cartesien et generation de trajectoire pour UR5 sous ROS 2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "cartesian_trajectory_node = ur5_cartesian_control.cartesian_trajectory_node:main",
        ],
    },
)
