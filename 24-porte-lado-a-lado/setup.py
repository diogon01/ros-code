from glob import glob
import os

from setuptools import setup

package_name = 'c24_porte'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'exemplos'), glob('exemplos/*.xml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 22: o porte lado a lado.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'comparar = c24_porte.comparar:main',
        ],
    },
)
