from setuptools import setup

name = 'powai_tracking'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'tracker = powai_tracking.tracker_node:main',
        'target_mover = powai_tracking.target_mover:main',
        'square_demo = powai_tracking.square_demo:main',
        'teleop = powai_tracking.teleop:main',
    ]},
)
