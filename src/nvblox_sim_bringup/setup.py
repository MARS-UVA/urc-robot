"""Install the standalone nvblox simulation launch package."""

import os
from glob import glob

from setuptools import setup


package_name = 'nvblox_sim_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xerix',
    maintainer_email='edpaschke@gmail.com',
    description='Nvblox launch configuration for the URC Gazebo simulation.',
    license='TODO: License declaration',
)
