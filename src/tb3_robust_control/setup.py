from glob import glob

from setuptools import find_packages, setup

package_name = 'tb3_robust_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/scenarios', glob('config/scenarios/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/robot', glob('robot/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Rassi M',
    maintainer_email='mahjoubrassil1@gmail.com',
    description='Robust nonlinear trajectory tracking of a TurtleBot3 (Gazebo and real robot)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'controller_node = tb3_robust_control.controller_node:main',
            'disturbance_node = tb3_robust_control.disturbance_node:main',
            'check_lidar_scale = tb3_robust_control.check_lidar_scale:main',
            'identify_robot = tb3_robust_control.identification:main',
            'lidar_pose_node = tb3_robust_control.lidar_pose_node:main',
            'scan_rotate_node = tb3_robust_control.scan_rotate_node:main',
            'plot_results = tb3_robust_control.plot_results:main',
            'run_experiments = tb3_robust_control.run_experiments:main',
        ],
    },
)
