import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'trcbf_ros'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TRCBF',
    maintainer_email='hanjw2496@yonsei.ac.kr',
    description='TRCBF safety filter node for the F1TENTH car (mocap ground truth)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'trcbf_node = trcbf_ros.trcbf_node:main',
        ],
    },
)
