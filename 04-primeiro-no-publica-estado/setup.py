from setuptools import find_packages, setup

package_name = 'c04_state'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 4: o primeiro nó publica o estado do UAV.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'uav_state = c04_state.uav_state:main',
            'battery_watch = c04_state.battery_watch:main',
        ],
    },
)
