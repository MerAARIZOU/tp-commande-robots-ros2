# setup.py
from glob import glob
import os
from setuptools import find_packages, setup

package_name = "robot_3r_dynamics_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.xacro")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Equipe Robotique",
    maintainer_email="enseignant@univ.dz",
    description="Simulation dynamique directe du bras 3R",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "plant_3r_node = robot_3r_dynamics_sim.plant_3r_node:main",
        ],
    },
)