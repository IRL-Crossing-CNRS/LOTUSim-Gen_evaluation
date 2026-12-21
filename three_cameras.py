#!/usr/bin/env python3
"""usage: three_cameras.py <bag folder> <time s> <out folder>. In the environment of env.sh.
Near that simulation time, the three images of the three cameras closest to each other in time:
results/cameras_{aerial,surface,underwater}.jpg and cameras.csv (the stamp of each image)."""
import csv, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage

bag, when, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
DOMAIN = {"x500_kinematic0": "aerial", "wamv_xdyn0": "surface", "bluerov_transect0": "underwater"}
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
images = {d: [] for d in DOMAIN.values()}
while reader.has_next():
    topic, raw, _ = reader.read_next()
    if topic.endswith("/image") and topic.split("/")[2] in DOMAIN:
        m = deserialize_message(raw, CompressedImage)
        stamp = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        if abs(stamp - when) < 2.0:
            images[DOMAIN[topic.split("/")[2]]].append((stamp, bytes(m.data)))
nearest = lambda d, t: min(images[d], key=lambda x: abs(x[0] - t))
best = min(([nearest(d, t) for d in images] for t, _ in images["surface"]), key=lambda v: max(x[0] for x in v) - min(x[0] for x in v))
with open(f"{out}/cameras.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["domain", "stamp_s"])
    for d, (stamp, jpg) in zip(images, best):
        w.writerow([d, round(stamp, 3)])
        open(f"{out}/cameras_{d}.jpg", "wb").write(jpg)
