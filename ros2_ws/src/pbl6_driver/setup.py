from glob import glob
from setuptools import find_packages, setup

package_name = 'pbl6_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial', 'PyYAML'],
    zip_safe=True,
    maintainer='PBL6',
    maintainer_email='todo@example.com',
    description='ROS2 driver for the PBL6 AR3 arm',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'driver_node = pbl6_driver.driver_node:main',
            'sim_robot = pbl6_driver.sim_robot:main',
            'control_node = pbl6_driver.control_node:main',
            'fake_arm_node = pbl6_driver.fake_arm_node:main',
            'j2_gravity = pbl6_driver.identify_gravity:main',
            'j2_gravity_collect = pbl6_driver.identify_gravity:collect_main',
        ],
    },
)
