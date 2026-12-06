from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'urc_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'world'), glob('world/*')),
        *[(os.path.join('share', package_name, os.path.dirname(path)), [path])
          for path in glob('models/*/*') if os.path.isfile(path)],
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xerix',
    maintainer_email='edpaschke@gmail.com',
    description='Gazebo simulation of the URC rover',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
