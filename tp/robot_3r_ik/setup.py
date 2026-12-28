from setuptools import find_packages, setup

package_name = 'robot_3r_ik'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Meriem L. AARIZOU',
    maintainer_email='meriem.aarizou@univ-mosta.dz',
    description='Modèle Géométrique Inverse analytique pour le robot 3R',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_3r_ik_node = robot_3r_ik.analytical_ik_node:main',
        ],
    },
)
