from glob import glob  # noqa: F401
from setuptools import setup

name = 'powai_flight'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'flight = powai_flight.flight_node:main',
        'teleop = powai_flight.teleop:main',
        'square_demo = powai_flight.square_demo:main',
    ]},
)
