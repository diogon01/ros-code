import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'c19_mavros'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob("config/*.yaml")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 19: MAVROS 2 e o adaptador de veículo sobre o ArduCopter.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            "flight_check = c19_mavros.flight_check:main",
            "watch_state = c19_mavros.watch_state:main",
        ],
    },
)
