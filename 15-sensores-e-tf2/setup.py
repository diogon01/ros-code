import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'c15_frames'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf.in')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 15: odometria, juntas e a árvore de frames (tf2).',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'frames = c15_frames.frames:main',
            'frame_probe = c15_frames.frame_probe:main',
        ],
    },
)
