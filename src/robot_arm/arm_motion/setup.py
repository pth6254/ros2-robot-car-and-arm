from setuptools import find_packages, setup

package_name = 'arm_motion'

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
    maintainer='pth6254',
    maintainer_email='117342307+pth6254@users.noreply.github.com',
    description='Analytic IK and MoveToPose action server/client for the 4-DOF arm',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'ik = arm_motion.ik_cli:main',
            'move_to_pose_server = arm_motion.move_to_pose_server:main',
            'move_to_pose = arm_motion.move_to_pose_client:main',
        ],
    },
)
