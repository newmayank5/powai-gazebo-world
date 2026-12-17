from glob import glob  # noqa: F401
from setuptools import setup

name = 'powai_planner'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'planner = powai_planner.planner_node:main',
    ]},
)
