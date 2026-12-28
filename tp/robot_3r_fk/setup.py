from setuptools import find_packages, setup

package_name = 'robot_3r_fk'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Meriem L. AARIZOU',
    maintainer_email='meriem.aarizou@univ-mosta.dz',
    description='Forward Kinematics for 3R Robot with DH',
    license='MIT License',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'robot_3r_fk_node = robot_3r_fk.dh_fk_node:main',
        ],
    },
)
