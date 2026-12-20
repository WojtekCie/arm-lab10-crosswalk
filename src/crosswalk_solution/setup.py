from glob import glob

from setuptools import setup

name = 'crosswalk_solution'

setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.launch.py')),
        ('share/' + name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Wojciech',
    maintainer_email='WojtekCie@users.noreply.github.com',
    description='Delivery robot at a crossing: traffic light, tracking, decisions, action /cross_street (Lab 10 ARM).',
    license='MIT',
    entry_points={'console_scripts': [
        'traffic_light_node = crosswalk_solution.traffic_light_node:main',
        'object_tracker_node = crosswalk_solution.object_tracker_node:main',
        'crossing_server = crosswalk_solution.crossing_server:main',
        'cross_client = crosswalk_solution.cross_client:main',
    ]},
)
