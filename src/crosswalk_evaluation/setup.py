from glob import glob

from setuptools import setup

name = 'crosswalk_evaluation'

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
    description='Automatyczna ocena rozwiązania na podstawie /debug (tylko pomiar, bez wpływu na robota).',
    license='MIT',
    entry_points={'console_scripts': [
        'evaluator = crosswalk_evaluation.evaluator:main',
    ]},
)
