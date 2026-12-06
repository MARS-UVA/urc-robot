from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'startup'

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
        (os.path.join('share', package_name, 'world'),
            glob('world/*')),
        *[(os.path.join('share', package_name, os.path.dirname(path)), [path]) for path in glob('models/*/*', recursive=True) if os.path.isfile(path)],
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xerix',
    maintainer_email='edpaschke@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_info = startup.mission_info:main',
            'point_lio_odometry = startup.point_lio_odometry:main',
        ],
    },
)
