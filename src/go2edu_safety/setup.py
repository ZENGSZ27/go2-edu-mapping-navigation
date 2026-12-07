import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2edu_safety'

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
    description='Safety arbiter for Go2 EDU velocity chain.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_arbiter_node = go2edu_safety.safety_arbiter_node:main',
        ],
    },
)
