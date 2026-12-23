from glob import glob

from setuptools import find_packages, setup

package_name = 'quad_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tuan',
    maintainer_email='tuan@yuilrobotics.local',
    description='RealSense D435if launch and compressed RGB + depth relay',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_relay_node = quad_camera.camera_relay_node:main',
        ],
    },
)
