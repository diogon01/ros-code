from glob import glob

from setuptools import find_packages, setup

package_name = 'c12_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 12: um robô de quatro pernas descrito em URDF com xacro.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'marcha = c12_robot.marcha:main',
        ],
    },
)
