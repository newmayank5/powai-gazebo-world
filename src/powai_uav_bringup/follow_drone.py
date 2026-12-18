"""Point the Gazebo window's camera at the drone, once the window is up."""
import os
import time

from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.transport13 import Node

# In track mode stand further back, so both drones are in the picture.
offset = (-4.5, 1.8, 1.6) if os.environ.get('DEMO') == 'track' else (-2.5, 0.6, 0.9)

message = CameraTrack()
message.track_mode = CameraTrack.FOLLOW
message.follow_target.name = 'uav'
message.follow_offset.x, message.follow_offset.y, message.follow_offset.z = offset
# How much of the gap the view closes each frame. Gazebo's default, 0.01, trails far behind.
message.follow_pgain = 0.25

node = Node()
publisher = node.advertise('/gui/track', CameraTrack)
end = time.time() + 120
while not publisher.has_connections() and time.time() < end:
    time.sleep(1)
for _ in range(3):  # the window may still be loading when it first connects
    time.sleep(3)
    publisher.publish(message)
