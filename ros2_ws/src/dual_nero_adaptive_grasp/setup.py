from glob import glob
import os
from setuptools import find_packages, setup


package_name = 'dual_nero_adaptive_grasp'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        (os.path.join('share', package_name), ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='todo@example.com',
    description=(
        'Adaptive stiffness force control and slip-aware force margin for '
        'the OmniPicker 3 gripper'),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'adaptive_grasp_node = '
            'dual_nero_adaptive_grasp.node:main',
            'calibrate_fingertips = '
            'dual_nero_adaptive_grasp.fingertip_calibration_node:main',
            'force_dashboard = '
            'dual_nero_adaptive_grasp.force_dashboard:main',
        ],
    },
)
