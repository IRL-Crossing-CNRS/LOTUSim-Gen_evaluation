#!/usr/bin/env python3
"""usage: rtf_from_bag.py <bag folder> > <run>/rtf.txt. Real-time factor: simulation time of /energy/renderer_poses against the wall clock
at which the bag received each message, over 10 s windows and over the whole run."""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from lotusim_msgs.msg import VesselPositionArray

reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
sim, wall = [], []
while reader.has_next():
    topic, raw, t = reader.read_next()
    if topic == "/energy/renderer_poses":
        m = deserialize_message(raw, VesselPositionArray)
        sim.append(m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec); wall.append(t * 1e-9)
sim, wall = np.array(sim), np.array(wall)
k = sim > sim[0] + 20  # after start-up
sim, wall = sim[k], wall[k]
win = [(sim[j] - sim[i]) / (wall[j] - wall[i]) for i in range(0, len(sim) - 100, 100) for j in [i + 100]]
print(f"overall {(sim[-1]-sim[0])/(wall[-1]-wall[0]):.3f} min10s {min(win):.3f} n {len(win)}")
