from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'my_best_robot_simulation_setup'

model_files = []
for root, _, filenames in os.walk('models'):
    for filename in filenames:
        source = os.path.join(root, filename)
        relative_dir = os.path.relpath(root, 'models')
        destination = os.path.join('share', package_name, 'models', relative_dir)
        model_files.append((destination, [source]))

setup(
    name=package_name,
    version='0.0.2',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ] + model_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ITMO Student',
    maintainer_email='student@example.com',
    description='ROS 2 Jazzy and Gazebo Sim package for laboratory work 5.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_controller = my_best_robot_simulation_setup.robot_controller:main',
        ],
    },
)
