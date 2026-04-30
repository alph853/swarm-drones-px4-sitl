from glob import glob

from setuptools import find_packages, setup

package_name = 'uavcons_swarm_agent'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ttd',
    maintainer_email='trung.do853@hcmut.edu.vn',
    description='Per-drone swarm agent and decentralized coordination algorithms.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # 'reynoids = uavcons_swarm_agent.reynoids:main',
            'swarm_agent = uavcons_swarm_agent.swarm_agent:main',
        ],
    },
)
