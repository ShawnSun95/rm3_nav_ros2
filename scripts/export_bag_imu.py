#!/usr/bin/env python3
"""Export IMU messages from a rosbag2 sqlite bag to CSV."""
"""usage: ./scripts/export_bag_imu.py /path/to/bag -t /imu/data_raw -o imu_raw.csv"""

from __future__ import annotations

import argparse
import csv
import sqlite3
from pathlib import Path

import rclpy.serialization
from sensor_msgs.msg import Imu


def find_db3(bag_path: Path) -> Path:
    if bag_path.is_file() and bag_path.suffix == ".db3":
        return bag_path

    if not bag_path.is_dir():
        raise FileNotFoundError(f"Bag path does not exist: {bag_path}")

    db_files = sorted(bag_path.glob("*.db3"))
    if not db_files:
        raise FileNotFoundError(f"No .db3 file found in bag directory: {bag_path}")
    if len(db_files) > 1:
        names = ", ".join(p.name for p in db_files)
        raise RuntimeError(f"Multiple .db3 files found; pass one explicitly: {names}")
    return db_files[0]


def default_output_path(bag_path: Path, topic: str) -> Path:
    stem = bag_path.stem if bag_path.is_file() else bag_path.name
    topic_name = topic.strip("/").replace("/", "_") or "imu"
    return bag_path.parent / f"{stem}_{topic_name}.csv"


def get_topic_id(cur: sqlite3.Cursor, topic: str) -> int:
    rows = list(cur.execute("select id, name, type from topics order by id"))
    for topic_id, name, msg_type in rows:
        if name == topic:
            if msg_type != "sensor_msgs/msg/Imu":
                raise TypeError(f"Topic {topic} has type {msg_type}, not sensor_msgs/msg/Imu")
            return int(topic_id)

    available = "\n".join(f"  {name} [{msg_type}]" for _, name, msg_type in rows)
    raise KeyError(f"Topic {topic} not found. Available topics:\n{available}")


def export_imu(db_path: Path, output_path: Path, topic: str) -> int:
    con = sqlite3.connect(str(db_path))
    cur = con.cursor()
    topic_id = get_topic_id(cur, topic)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    first_header_time = None

    with output_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "index",
                "bag_time_sec",
                "header_time_sec",
                "relative_time_sec",
                "frame_id",
                "orientation_x",
                "orientation_y",
                "orientation_z",
                "orientation_w",
                "angular_velocity_x",
                "angular_velocity_y",
                "angular_velocity_z",
                "linear_acceleration_x",
                "linear_acceleration_y",
                "linear_acceleration_z",
                "orientation_covariance_0",
                "angular_velocity_covariance_0",
                "linear_acceleration_covariance_0",
            ]
        )

        query = "select timestamp, data from messages where topic_id=? order by timestamp"
        for bag_time_ns, data in cur.execute(query, (topic_id,)):
            msg = rclpy.serialization.deserialize_message(data, Imu)
            header_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if first_header_time is None:
                first_header_time = header_time
            relative_time = header_time - first_header_time

            writer.writerow(
                [
                    count,
                    bag_time_ns * 1e-9,
                    header_time,
                    relative_time,
                    msg.header.frame_id,
                    msg.orientation.x,
                    msg.orientation.y,
                    msg.orientation.z,
                    msg.orientation.w,
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z,
                    msg.orientation_covariance[0],
                    msg.angular_velocity_covariance[0],
                    msg.linear_acceleration_covariance[0],
                ]
            )
            count += 1

    con.close()
    return count


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Export sensor_msgs/msg/Imu messages from a rosbag2 sqlite bag to CSV."
    )
    parser.add_argument("bag", type=Path, help="Path to a rosbag2 directory or a .db3 file")
    parser.add_argument("-t", "--topic", default="/imu/data", help="IMU topic name")
    parser.add_argument("-o", "--output", type=Path, help="Output CSV path")
    args = parser.parse_args()

    db_path = find_db3(args.bag)
    output_path = args.output or default_output_path(args.bag, args.topic)
    count = export_imu(db_path, output_path, args.topic)
    print(f"Exported {count} IMU messages from {args.topic} to {output_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
