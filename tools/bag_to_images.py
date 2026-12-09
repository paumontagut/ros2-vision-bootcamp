"""Extract images from a rosbag2 to PNG files, without playing it (no ROS graph needed).

Run:   python3 bag_to_images.py <bag_folder> /camera/image_raw out_dir [--every 5]
Info:  ros2 bag info <bag_folder>       (topics, types, counts, storage format)

Works with sensor_msgs/Image and sensor_msgs/CompressedImage. Storage is
detected from the bag (sqlite3 in Humble, mcap by default from Jazzy).
"""

import argparse
import os

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("topic")
    ap.add_argument("out_dir")
    ap.add_argument("--every", type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out_dir, exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    storage_id = "mcap" if any(f.endswith(".mcap") for f in os.listdir(a.bag)) else "sqlite3"
    reader.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=storage_id),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if a.topic not in types:
        raise SystemExit(f"{a.topic} not in bag. Topics: {sorted(types)}")
    msg_type = get_message(types[a.topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[a.topic]))

    bridge, n, saved = CvBridge(), 0, 0
    while reader.has_next():
        _, data, stamp_ns = reader.read_next()
        n += 1
        if (n - 1) % a.every:
            continue
        msg = deserialize_message(data, msg_type)
        if types[a.topic].endswith("CompressedImage"):
            img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
        else:
            enc = "passthrough" if msg.encoding in ("16UC1", "32FC1", "mono16") else "bgr8"
            img = bridge.imgmsg_to_cv2(msg, enc)
        cv2.imwrite(os.path.join(a.out_dir, f"{stamp_ns}.png"), img)
        saved += 1
    print(f"{saved} images saved to {a.out_dir}/ ({n} messages on {a.topic})")


if __name__ == "__main__":
    main()
