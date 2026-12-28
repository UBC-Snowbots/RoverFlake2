from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'cameras'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rv',
    maintainer_email='benjamintnewington@gmail.com',
    description='ROS 2 camera drivers, PTZ control, launch files, and configuration.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ipcamera = cameras.ipcamera:main',
            'ipcamerazoom = cameras.ip_camera_zoom:main',
            'ip_camera_zoom = cameras.ip_camera_zoom:main',
            'panorama_node = cameras.panorama_node:main',
            'pitch_tilt_node = cameras.pitch_tilt_node:main',
        ],
    },
)
