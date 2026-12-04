from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'arm_apps'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='Digital twin, virtual ToF sensor and 2D scanner for the 4-DOF arm',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'command_ghost = arm_apps.command_ghost:main',
            'slider_teleop = arm_apps.slider_teleop:main',
            'tof_sim = arm_apps.tof_sim:main',
            'arm_scanner = arm_apps.arm_scanner:main',
        ],
    },
)
