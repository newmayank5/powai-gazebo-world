"""Point the Gazebo window's camera at the drone, once the window is up."""
import os
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.transport13 import Node

# In track mode stand further back, so both drones are in the picture.
offset = (-4.5, 1.8, 1.6) if os.environ.get('DEMO') == 'track' else (-2.5, 0.6, 0.9)
node = Node()
for _ in range(60):
    ok, reply = node.request('/gui/follow', StringMsg(data='uav'), StringMsg, Boolean, 2000)
    if ok and reply.data:
        node.request('/gui/follow/offset', Vector3d(x=offset[0], y=offset[1], z=offset[2]),
                     Vector3d, Boolean, 2000)
        break
    time.sleep(2)
