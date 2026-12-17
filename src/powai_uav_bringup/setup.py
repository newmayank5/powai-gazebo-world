from glob import glob
from setuptools import setup

name = 'powai_uav_bringup'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/config', glob('config/*.yaml')),
        ('share/' + name + '/models/powai_uav', ['models/powai_uav/model.sdf']),
        ('share/' + name + '/models/target_drone', ['models/target_drone/model.sdf']),
    ],
    entry_points={'console_scripts': [
        'target_mover = powai_uav_bringup.target_mover:main',
    ]},
)
