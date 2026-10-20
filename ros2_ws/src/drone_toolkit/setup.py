from setuptools import find_packages, setup

package_name = 'drone_toolkit'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Yufan Cao', maintainer_email='yufan.cao@berkeley.edu',
    description='Pure-Python helper library shared by all drone packages', license='GPL-3.0',
    tests_require=['pytest'], entry_points={'console_scripts': []},
)
