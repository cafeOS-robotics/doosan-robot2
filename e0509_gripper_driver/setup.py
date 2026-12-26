from glob import glob

from setuptools import find_packages, setup

package_name = 'e0509_gripper_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cafeOS robotics',
    maintainer_email='noreply@cafeos.invalid',
    description='RH-P12-RN(A) driver over the Doosan E0509 flange serial port',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gripper_driver = e0509_gripper_driver.node:main',
        ],
    },
)
