import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_actuation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yufan Cao',
    maintainer_email='yufan.cao@berkeley.edu',
    description='Payload release actuator interface (mock / serial)',
    license='GPL-3.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'actuator_node = drone_actuation.actuator_node:main',
        ],
    },
)
