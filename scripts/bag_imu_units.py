"""Check that a rosbag2 bag's IMU acceleration is in m/s^2, from its first messages.

Some public datasets (Koide's MID-360 sequences among them) record the
acceleration in g. Played as it is, the odometry reads a gravity of 1 m/s^2 and
the run measures something else entirely. Gravity alone keeps |a| near 9.8 in
m/s^2 (a moving sensor adds a little), and near 1 in g, so the mean norm of the
first messages tells the two apart. Only the first ``messages`` IMU messages are
read: a sqlite3 bag is queried directly, an mcap bag through rosbag2_py.
"""

from __future__ import annotations

import math
import sqlite3
import struct
from pathlib import Path

IMU_TYPE = "sensor_msgs/msg/Imu"
# Mean |a| below this over the first messages: the acceleration is taken to be in g.
G_UNITS_MAX_MEAN_NORM = 3.0
DEFAULT_MESSAGES = 100


class ImuUnitsError(ValueError):
    """The bag's IMU acceleration looks like it is in g, not m/s^2."""


def _align(offset: int, size: int) -> int:
    return (offset + size - 1) // size * size


def imu_linear_acceleration(data: bytes) -> tuple:
    """(ax, ay, az) of a CDR-serialized sensor_msgs/msg/Imu."""
    if len(data) < 8:
        raise ValueError("IMU message too short")
    endian = "<" if data[1] & 1 else ">"
    body = memoryview(data)[4:]
    # std_msgs/Header: int32 sec, uint32 nanosec, string frame_id.
    (length,) = struct.unpack_from(endian + "I", body, 8)
    offset = 12 + length
    # orientation (4), its covariance (9), angular_velocity (3) and its
    # covariance (9) doubles come before linear_acceleration.
    offset = _align(offset, 8) + 8 * (4 + 9 + 3 + 9)
    if offset + 24 > len(body):
        raise ValueError("IMU message too short")
    return struct.unpack_from(endian + "3d", body, offset)


def _storage_files(bag: Path, suffix: str) -> list:
    bag = Path(bag)
    if bag.is_file():
        return [bag] if bag.suffix == suffix else []
    return sorted(bag.glob("*" + suffix))


def bag_imu_topics(bag: Path) -> list:
    """Names of the bag's sensor_msgs/msg/Imu topics."""
    databases = _storage_files(bag, ".db3")
    if databases:
        names = set()
        for database in databases:
            with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as connection:
                names.update(
                    name
                    for (name,) in connection.execute(
                        "SELECT name FROM topics WHERE type = ?", (IMU_TYPE,)
                    )
                )
        return sorted(names)
    return sorted(
        name for name, kind in _rosbag2_topics(bag).items() if kind == IMU_TYPE
    )


def _rosbag2_topics(bag: Path) -> dict:
    reader = _rosbag2_reader(bag)
    return {topic.name: topic.type for topic in reader.get_all_topics_and_types()}


def _rosbag2_reader(bag: Path):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    storage_id = "mcap" if _storage_files(bag, ".mcap") else ""
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
        rosbag2_py.ConverterOptions("", ""),
    )
    return reader


def first_imu_messages(bag: Path, topic: str, messages: int = DEFAULT_MESSAGES):
    """Serialized data of up to ``messages`` first messages of ``topic``."""
    databases = _storage_files(bag, ".db3")
    found = []
    for database in databases:
        with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as connection:
            row = connection.execute(
                "SELECT id FROM topics WHERE name = ?", (topic,)
            ).fetchone()
            if row is None:
                continue
            found.extend(
                bytes(data)
                for (data,) in connection.execute(
                    "SELECT data FROM messages WHERE topic_id = ? ORDER BY id LIMIT ?",
                    (row[0], messages - len(found)),
                )
            )
        if len(found) >= messages:
            return found
    if databases:
        return found
    import rosbag2_py

    reader = _rosbag2_reader(bag)
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next() and len(found) < messages:
        name, data, _ = reader.read_next()
        if name == topic:
            found.append(bytes(data))
    return found


def mean_acceleration_norm(bag: Path, topic: str, messages: int = DEFAULT_MESSAGES):
    """(mean |a|, messages read) over the first messages of ``topic``; (nan, 0) without any."""
    norms = []
    for data in first_imu_messages(bag, topic, messages):
        a = imu_linear_acceleration(data)
        if all(math.isfinite(v) for v in a):
            norms.append(math.sqrt(sum(v * v for v in a)))
    if not norms:
        return math.nan, 0
    return sum(norms) / len(norms), len(norms)


def check_imu_units(bag: Path, topics, messages: int = DEFAULT_MESSAGES) -> dict:
    """Mean |a| of each of ``topics`` that the bag has as an IMU topic.

    Raises ImuUnitsError when one looks like it is in g."""
    present = set(bag_imu_topics(bag))
    means = {}
    for topic in topics:
        if topic not in present or topic in means:
            continue
        mean, count = mean_acceleration_norm(bag, topic, messages)
        means[topic] = mean
        if count and mean < G_UNITS_MAX_MEAN_NORM:
            raise ImuUnitsError(
                f"IMU topic {topic} of {bag} looks like it is in g, not m/s^2: mean "
                f"|linear_acceleration| over its first {count} messages is {mean:.2f} "
                f"(gravity alone is 9.81 m/s^2). Play a bag with the acceleration "
                "scaled to m/s^2 (for Koide's sequences, the scaled bag made by "
                "lidar_slam_ros2/tools/readme_media/scale_imu_bag.py, see "
                "docs/koide-online-replay.md), or skip this check if the units are "
                "known to be right."
            )
    return means
