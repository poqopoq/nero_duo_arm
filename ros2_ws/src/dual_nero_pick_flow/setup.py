from glob import glob
import os
from setuptools import find_packages, setup


package_name = 'dual_nero_pick_flow'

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
        (os.path.join('share', package_name, 'config', 'profiles', 'current'),
         glob('config/profiles/current/*.yaml')),
        (os.path.join('share', package_name, 'config', 'profiles', 'paper_tube'),
         glob('config/profiles/paper_tube/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),
        (os.path.join('share', package_name, 'scripts'),
         ['dual_nero_pick_flow/sam_service.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='todo@example.com',
    description=(
        'OpenCV-triggered pre-grasp and adaptive-force pick flow for NERO'),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_flow_node = dual_nero_pick_flow.flow_node:main',
            'opencv_object_detector = '
            'dual_nero_pick_flow.detector_node:main',
            'sam_object_detector = '
            'dual_nero_pick_flow.sam_detector_node:main',
        ],
    },
)
