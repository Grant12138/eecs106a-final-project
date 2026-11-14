from setuptools import find_packages, setup

package_name = 'estimation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='grantluo',
    maintainer_email='grant12138@gmail.com',
    description='Target estimator: detection rays to a filtered ground position in PX4 local NED',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'target_estimator = estimation.target_estimator:main',
        ],
    },
)
