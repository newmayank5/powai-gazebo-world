from glob import glob  # noqa: F401
from setuptools import setup

name = 'powai_detector'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    entry_points={'console_scripts': [
        'detector = powai_detector.detector_node:main',
        'viewer = powai_detector.viewer_node:main',
        'annotate = powai_detector.annotate_node:main',
        'chase_camera = powai_detector.chase_camera_node:main',
        'recorder = powai_detector.recorder_node:main',
    ]},
)
