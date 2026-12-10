from glob import glob
import os

from setuptools import setup

package_name = 'c25_diag'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Diogo Henrique Fragoso',
    maintainer_email='noreply@example.com',
    description='Capítulo 23: diagnóstico, o grafo visto de fora.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'publicador = c25_diag.cena:publicador',
            'assinante = c25_diag.cena:assinante',
            'diagnosticar = c25_diag.diagnosticar:main',
        ],
    },
)
