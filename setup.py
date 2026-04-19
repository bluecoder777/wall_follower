from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'wall_follower'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@student.rmit.edu.au',
    description='SNC Challenge: Navigation, Path Tracking, and Hazard Detection',
    license='RMIT IP - Not for distribution',
    entry_points={
        'console_scripts': [
            f'navigation_logic = {package_name}.navigation_logic:main',
            f'path_tracker = {package_name}.path_tracker:main',
            f'hazard_detector = {package_name}.hazard_detector:main',
        ],
    },
)