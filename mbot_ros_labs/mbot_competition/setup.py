from glob import glob

from setuptools import find_packages, setup

package_name = 'mbot_competition'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aobo Guo',
    maintainer_email='aoboguo@umich.edu',
    description='Botlab competition missions',
    license='MIT',
    entry_points={
        'console_scripts': [
            'tag_mapper = mbot_competition.tag_mapper:main',
            'patrol_node = mbot_competition.patrol_node:main',
            'forklift_node = mbot_competition.forklift_node:main',
            'warehouse_node = mbot_competition.warehouse_node:main',
        ],
    },
)
