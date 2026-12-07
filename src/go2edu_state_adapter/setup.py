import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2edu_state_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2-edu.local',
    description='Ground-truth odometry and TF state adapter for Go2 EDU.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_adapter_node = go2edu_state_adapter.state_adapter_node:main',
        ],
    },
)
