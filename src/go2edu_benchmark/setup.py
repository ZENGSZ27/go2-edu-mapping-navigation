import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2edu_benchmark'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['tests', 'test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('lib', package_name), glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Go2 EDU Team',
    maintainer_email='dev@go2edu.local',
    description='Automated scenario benchmark and metric suite for Go2 EDU.',
    license='BSD',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'run_scenario_benchmark = go2edu_benchmark.runner:main',
        ],
    },
)
