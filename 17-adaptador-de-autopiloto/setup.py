import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'c17_vehicle'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 17: a interface do veículo e o agente de varredura sobre ela.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'scan_agent = c17_vehicle.scan_agent:main',
        ],
    },
)
