from glob import glob

from setuptools import find_packages, setup

package_name = 'uavcons_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ttd',
    maintainer_email='trung.do853@hcmut.edu.vn',
    description='Launch and configuration package for the UAVCONS PX4 swarm SITL stack.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
        ],
    },
)
