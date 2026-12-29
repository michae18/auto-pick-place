import os
from glob import glob
from setuptools import setup

package_name = 'project_perception'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='min',
    maintainer_email='min@todo.todo',
    description='Red cube detection from RGB-D cameras',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'cube_detector = project_perception.cube_detector:main',
    ]},
)
