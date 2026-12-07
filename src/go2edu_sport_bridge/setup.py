import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2edu_sport_bridge'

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
    description='Sport velocity bridge for Go2 EDU simulation and SDK2 hardware skeleton.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sport_bridge_node = go2edu_sport_bridge.sport_bridge_node:main',
            'real_estop_cli = go2edu_sport_bridge.real_estop_cli:main',
        ],
    },
)
