"""Writes the worlds used for flying, with the drones built in:
powai_uav.sdf (your drone) and powai_uav_target.sdf (plus a target to follow).

Usage: python make_world.py <powai.sdf> <models folder> <output folder>
"""
import pathlib
import re
import sys

source, models, output = map(pathlib.Path, sys.argv[1:4])


def drone(folder, name, pose):
    text = (models / folder / 'model.sdf').read_text()
    model = re.search(r'<model name="[^"]+">(.*)</model>', text, re.S).group(1)
    return f'<model name="{name}"><pose>{pose} 0 0 0</pose>{model}</model>\n'


world = source.read_text(encoding='utf-8')
# The fixed overview camera is dropped: one less camera to render.
world = re.sub(r'\s*<model name="overview_camera">.*?</model>', '', world, flags=re.S)
uav = drone('powai_uav', 'uav', '30 0 2.1')
target = drone('target_drone', 'target', '45 -4 65')
for name, drones in (('powai_uav', uav), ('powai_uav_target', uav + target)):
    (output / f'{name}.sdf').write_text(world.replace('</world>', drones + '</world>'),
                                        encoding='utf-8')
