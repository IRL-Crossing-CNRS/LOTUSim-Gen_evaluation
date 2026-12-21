#!/usr/bin/env python3
"""usage: bag_streams.py <bag folder> <out folder>. In the environment of env.sh.
Writes streams.csv (one row per topic) and image_pairs.csv: each image's stamp against its nearest ground-truth pose,
and its latency, the wall-clock time between the simulation reaching the image's stamp and the image reaching the bag."""
import bisect, csv, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from lotusim_msgs.msg import VesselPositionArray
from sensor_msgs.msg import CompressedImage

bag, out = sys.argv[1:3]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
counts, first, last, images, poses = {t.name: 0 for t in reader.get_all_topics_and_types()}, {}, {}, [], []
image_wall, pose_wall, names = [], [], []
stamp = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
while reader.has_next():
    topic, raw, t = reader.read_next()
    counts[topic] += 1; first.setdefault(topic, t); last[topic] = t
    if topic.endswith("/image"): names.append(topic); images.append(stamp(deserialize_message(raw, CompressedImage))); image_wall.append(t * 1e-9)
    if topic.endswith("renderer_poses"): poses.append(stamp(deserialize_message(raw, VesselPositionArray))); pose_wall.append(t * 1e-9)
with open(f"{out}/streams.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["topic", "messages", "duration_s", "rate_hz"])
    for topic, n in sorted(counts.items()):
        d = (last.get(topic, 0) - first.get(topic, 0)) * 1e-9
        w.writerow([topic, n, round(d, 1), round(n / d, 2) if d else 0])
order = sorted(range(len(poses)), key=lambda i: poses[i])
poses, pose_wall = [poses[i] for i in order], [pose_wall[i] for i in order]
import numpy as np
with open(f"{out}/image_pairs.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["image_stamp_s", "pair_s", "latency_s", "topic"])
    for s, wall, name in zip(images, image_wall, names):
        i = bisect.bisect(poses, s); near = min(poses[max(0, i - 1):i + 1], key=lambda p: abs(p - s))
        w.writerow([s, round(s - near, 4), round(wall - float(np.interp(s, poses, pose_wall)), 4), name])
