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
# A real sky, so the camera sees something closer to a photograph. Sun shadows stay off:
# they painted stripes across the building walls.
world = world.replace('<shadows>false</shadows>', '<shadows>false</shadows>\n      <sky></sky>')
uav = drone('powai_uav', 'uav', '30 0 2.1')
target = drone('target_drone', 'target', '37 0 24')
# Third-person camera. It only renders while someone is looking through it.
chase = ('<model name="chase"><pose>27.6 0 2.9 0 0 0</pose><link name="link"><gravity>false</gravity>'
         '<inertial><mass>0.1</mass><inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz></inertia></inertial>'
         '<sensor name="chase" type="camera"><pose>0 0 0 0 0.3 0</pose><topic>chase/image</topic>'
         '<update_rate>30</update_rate><always_on>0</always_on><camera><horizontal_fov>1.25</horizontal_fov>'
         '<image><width>1280</width><height>800</height></image><clip><near>0.1</near><far>2000</far></clip>'
         '</camera></sensor></link>'
         '<plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">'
         '<topic>chase/cmd_vel</topic></plugin>'
         '<plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">'
         '<odom_topic>chase/odometry</odom_topic><odom_publish_frequency>60</odom_publish_frequency>'
         '<dimensions>3</dimensions></plugin></model>\n')

for name, drones in (('powai_uav', uav + chase), ('powai_uav_target', uav + target + chase)):
    (output / f'{name}.sdf').write_text(world.replace('</world>', drones + '</world>'),
                                        encoding='utf-8')
