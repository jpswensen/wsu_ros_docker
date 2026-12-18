from glob import glob
import os

from setuptools import setup

package_name = 'floating_camera'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='me485',
    maintainer_email='me485@todo.todo',
    description='Gazebo (gz sim) floating camera with spheres, intrinsics '
                'config, and motion controller.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_controller.py = floating_camera.camera_controller:main',
            'camera_demo.py = floating_camera.camera_demo:main',
        ],
    },
)
