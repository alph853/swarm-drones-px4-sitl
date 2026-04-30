from glob import glob

from setuptools import find_packages, setup

package_name = 'uavcons_px4_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ttd',
    maintainer_email='trung.do853@hcmut.edu.vn',
    description='ROS 2 bridge for PX4 offboard velocity control, odometry, and frame transforms.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'px4_offboard_controller = uavcons_px4_bridge.px4_bridge:main',
            'px4_bridge = uavcons_px4_bridge.px4_bridge:main',
        ],
    },
)
