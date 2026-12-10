from setuptools import find_packages, setup

package_name = 'c11_lifecycle'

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
    description='Capítulo 11: variante gerenciada (lifecycle) do nó de estado.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'managed_state = c11_lifecycle.managed_state:main',
            'bring_up = c11_lifecycle.bring_up:main',
        ],
    },
)
