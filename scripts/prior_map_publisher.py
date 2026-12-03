#!/usr/bin/env python3
"""Publish one complete prior map plus balanced, latched RViz chunks.

The full /Laser_map topic is kept intact for RaLiLoc2. The chunk topics are
visualization-only and partition the same binary PCD records spatially.
"""

import os
import sys
import time

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


_ROS_FIELD_TYPES = {
    ("F", 4): PointField.FLOAT32,
    ("F", 8): PointField.FLOAT64,
    ("I", 1): PointField.INT8,
    ("I", 2): PointField.INT16,
    ("I", 4): PointField.INT32,
    ("U", 1): PointField.UINT8,
    ("U", 2): PointField.UINT16,
    ("U", 4): PointField.UINT32,
}


def read_binary_pcd_header(path):
    header = {}
    with open(path, "rb") as stream:
        while True:
            line = stream.readline()
            if not line:
                raise RuntimeError("PCD header ended before DATA")
            text = line.decode("ascii", errors="strict").strip()
            if not text or text.startswith("#"):
                continue
            parts = text.split()
            key = parts[0].upper()
            if key == "DATA":
                if len(parts) < 2:
                    raise RuntimeError("Malformed PCD DATA header")
                return header, parts[1].lower(), stream.tell()
            header[key] = parts[1:]


def parse_pcd(path):
    header, data_mode, data_offset = read_binary_pcd_header(path)
    if data_mode != "binary":
        raise RuntimeError(
            "Only uncompressed binary PCD is supported; DATA is %s" % data_mode
        )

    names = header.get("FIELDS", [])
    sizes = [int(value) for value in header.get("SIZE", [])]
    types = header.get("TYPE", [])
    counts = [int(value) for value in header.get("COUNT", ["1"] * len(names))]
    if not names or not (len(names) == len(sizes) == len(types) == len(counts)):
        raise RuntimeError("Inconsistent PCD FIELDS/SIZE/TYPE/COUNT header")

    offsets = {}
    fields = []
    point_step = 0
    for name, size, field_type, count in zip(names, sizes, types, counts):
        key = (field_type.upper(), size)
        if key not in _ROS_FIELD_TYPES:
            raise RuntimeError("Unsupported PCD field %s: %s x %d" % (name, field_type, size))
        offsets[name] = point_step
        fields.append(
            PointField(
                name=name,
                offset=point_step,
                datatype=_ROS_FIELD_TYPES[key],
                count=count,
            )
        )
        point_step += size * count

    width = int(header.get("WIDTH", ["0"])[0])
    height = int(header.get("HEIGHT", ["1"])[0])
    point_count = int(header.get("POINTS", [str(width * height)])[0])
    if point_count <= 0 or point_step <= 0:
        raise RuntimeError("PCD contains no points")
    expected_bytes = point_count * point_step
    if os.path.getsize(path) < data_offset + expected_bytes:
        raise RuntimeError("PCD binary data is shorter than its header declares")
    if not all(name in offsets for name in ("x", "y", "z")):
        raise RuntimeError("PCD must contain x, y and z fields")
    for name in ("x", "y", "z"):
        if sizes[names.index(name)] != 4 or types[names.index(name)].upper() != "F":
            raise RuntimeError("PCD %s field must be float32" % name)

    raw = np.memmap(
        path,
        dtype=np.uint8,
        mode="r",
        offset=data_offset,
        shape=(point_count, point_step),
    )
    coordinates = {
        name: np.ndarray(
            shape=(point_count,),
            dtype="<f4",
            buffer=raw,
            offset=offsets[name],
            strides=(point_step,),
        )
        for name in ("x", "y", "z")
    }
    return raw, point_count, point_step, fields, coordinates


def split_balanced(indices, coordinates, leaf_count):
    """Recursively bisect the longest spatial axis into balanced leaves."""
    if leaf_count <= 1:
        return [indices]
    if indices.size <= 1:
        return [indices] + [np.empty((0,), dtype=np.int64) for _ in range(leaf_count - 1)]

    left_leaves = leaf_count // 2
    right_leaves = leaf_count - left_leaves
    left_count = max(1, min(indices.size - 1, indices.size * left_leaves // leaf_count))

    extents = []
    axis_values = []
    for axis in ("x", "y", "z"):
        values = coordinates[axis][indices]
        axis_values.append(values)
        extents.append(float(np.max(values) - np.min(values)))
    split_axis = int(np.argmax(extents))
    order = np.argpartition(axis_values[split_axis], left_count)
    left = indices[order[:left_count]]
    right = indices[order[left_count:]]

    return split_balanced(left, coordinates, left_leaves) + split_balanced(
        right, coordinates, right_leaves
    )


def make_cloud_message(data, width, point_step, fields, frame_id, is_dense=True):
    msg = PointCloud2()
    msg.header = Header(stamp=rospy.Time(0), frame_id=frame_id)
    msg.height = 1
    msg.width = int(width)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = int(point_step)
    msg.row_step = int(width * point_step)
    msg.data = data
    msg.is_dense = bool(is_dense)
    return msg


class PriorMapChunkPublisher:
    def __init__(self):
        self.pcd_path = rospy.get_param("~pcd_path", "")
        if not self.pcd_path:
            self.pcd_path = rospy.get_param("/reloc/map_path", "")
        self.map_topic = rospy.get_param("~map_topic", "/Laser_map")
        self.frame_id = rospy.get_param("~frame_id", "camera_init")
        self.chunk_prefix = rospy.get_param("~chunk_topic_prefix", "/prior_map/chunk")
        self.chunk_count = max(1, min(64, int(rospy.get_param("~map_chunk_count", 16))))

        if not self.pcd_path:
            raise RuntimeError("~pcd_path is empty")
        rospy.set_param("~chunks_ready", False)

        start = time.time()
        raw, point_count, point_step, fields, coordinates = parse_pcd(self.pcd_path)
        valid = np.isfinite(coordinates["x"]) & np.isfinite(coordinates["y"]) & np.isfinite(
            coordinates["z"]
        )
        valid_indices = np.flatnonzero(valid)

        # Keep the backend input complete and unmodified. Latching means the
        # backend can subscribe after startup without requiring repeated 90 MB
        # map transmissions.
        self.full_pub = rospy.Publisher(self.map_topic, PointCloud2, queue_size=1, latch=True)
        self.full_pub.publish(
            make_cloud_message(
                raw.tobytes(order="C"),
                point_count,
                point_step,
                fields,
                self.frame_id,
                is_dense=(valid_indices.size == point_count),
            )
        )
        rospy.loginfo(
            "[prior_map] Published complete map: %d points, %.1f MB on %s (latched)",
            point_count,
            point_count * point_step / (1024.0 * 1024.0),
            self.map_topic,
        )

        chunks = split_balanced(valid_indices.astype(np.int64, copy=False), coordinates, self.chunk_count)
        self.chunk_pubs = [
            rospy.Publisher("%s_%02d" % (self.chunk_prefix, index), PointCloud2, queue_size=1, latch=True)
            for index in range(self.chunk_count)
        ]

        total_chunk_points = 0
        for index, chunk_indices in enumerate(chunks):
            chunk_data = raw[chunk_indices, :].tobytes(order="C")
            self.chunk_pubs[index].publish(
                make_cloud_message(
                    chunk_data,
                    chunk_indices.size,
                    point_step,
                    fields,
                    self.frame_id,
                    is_dense=True,
                )
            )
            total_chunk_points += int(chunk_indices.size)
            rospy.loginfo(
                "[prior_map] Chunk %02d/%02d: %d points -> %s_%02d",
                index + 1,
                self.chunk_count,
                chunk_indices.size,
                self.chunk_prefix,
                index,
            )

        rospy.set_param("~chunks_ready", True)
        rospy.loginfo(
            "[prior_map] Ready: %d chunks, %d/%d finite points, %.2f s; full map remains on %s",
            self.chunk_count,
            total_chunk_points,
            point_count,
            time.time() - start,
            self.map_topic,
        )


if __name__ == "__main__":
    rospy.init_node("prior_map_chunk_publisher")
    try:
        node = PriorMapChunkPublisher()
        rospy.spin()
    except Exception as exc:
        rospy.logfatal("[prior_map] %s", exc)
        sys.exit(1)
