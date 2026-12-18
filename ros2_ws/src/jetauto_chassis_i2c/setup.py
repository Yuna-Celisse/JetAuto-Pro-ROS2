from glob import glob
from setuptools import find_packages, setup

package_name = 'jetauto_chassis_i2c'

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
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JetAuto Arm Course Project',
    maintainer_email='jetauto-arm@example.com',
    description='ROS 2 port of the legacy JetAuto I2C encoder-motor chassis driver.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'chassis_i2c_node = jetauto_chassis_i2c.chassis_node:main',
            'chassis_client = jetauto_chassis_i2c.chassis_client:main',
        ],
    },
)
