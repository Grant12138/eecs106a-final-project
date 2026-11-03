from glob import glob

from setuptools import find_packages, setup

package_name = 'landing_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zimu Wang',
    maintainer_email='zm.wang@berkeley.edu',
    description='Target detection and estimation for precision landing',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'target_estimator = landing_perception.target_estimator_node:main',
        ],
    },
)
