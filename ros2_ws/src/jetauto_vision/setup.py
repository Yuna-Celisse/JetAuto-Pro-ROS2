from glob import glob
from setuptools import find_packages, setup

package_name = 'jetauto_vision'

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
    description='USB camera capture and color target detection for JetAuto Pro.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = jetauto_vision.camera_node:main',
            'vision_node = jetauto_vision.vision_node:main',
        ],
    },
)
