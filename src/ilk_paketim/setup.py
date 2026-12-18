import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'ilk_paketim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gizem',
    maintainer_email='gizem@todo.todo',
    description='Otonom robot paketi',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'otonom_kacis = ilk_paketim.otonom_kacis:main',
            'park_kacis = ilk_paketim.park_kacis:main',
        ],
    },
)
