from setuptools import find_packages, setup

package_name = 'jetauto_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/arm.launch.py']),
        ('share/' + package_name + '/config', ['config/arm.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JetAuto Arm Course Project',
    maintainer_email='jetauto-arm@example.com',
    description='Persistent UART driver and ROS 2 interfaces for the JetAuto Pro arm.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_node = jetauto_arm.arm_node:main',
            'arm_client = jetauto_arm.ros_client:main',
        ],
    },
)
