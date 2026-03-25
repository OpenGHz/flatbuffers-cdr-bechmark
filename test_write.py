import math
import time
import flatbuffers
from typing import Tuple, Optional, Set
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float32MultiArray
from mcap.writer import Writer
from mcap.well_known import SchemaEncoding, MessageEncoding
from rclpy.serialization import serialize_message
from rosidl_adapter.parser import parse_message_file, Field
from rosidl_runtime_py import set_message_fields, get_interface_path  # noqa: F401
from foxglove_schemas_flatbuffer import get_schema
from importlib.resources import read_binary
from typing import Any
from foxglove_schemas_flatbuffer import PoseInFrame, Pose, Vector3, Quaternion, Time
from mcap_data_loader.schemas.airbot_fbs import FloatArray
import numpy as np


"""Encode and decode example for the foxglove_schemas_flatbuffer.PoseInFrame schema.

This example uses a plain dictionary as input and output, so it does not depend
on ROS packages.

Expected input format:
    {
        "header": {
            "frame_id": "base_link",
            "stamp": {"sec": 123, "nsec": 456789000},
        },
        "pose": {
            "position": {"x": 1.0, "y": 2.0, "z": 3.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }
"""


def get_airbot_fbs_tuple(fbs_cls: type) -> Tuple[str, bytes]:
    name = fbs_cls.__name__.split(".")[-1]
    return (
        f"airbot_fbs.{name}",
        read_binary("mcap_data_loader.schemas.airbot_fbs.bfbs", f"{name}.bfbs"),
    )


def add_float_array(builder, data: np.ndarray) -> bytes:
    arr = np.asarray(data, dtype=np.float32)
    vec_data = builder.CreateNumpyVector(arr)
    FloatArray.Start(builder)
    FloatArray.AddValues(builder, vec_data)
    end_data = FloatArray.End(builder)
    builder.Finish(end_data)
    msg_data = bytes(builder.Output())
    builder.Clear()
    return msg_data


def encode_pose_in_frame_dict(
    builder: flatbuffers.Builder, msg: dict[str, Any]
) -> bytes:
    """Encode a PoseInFrame-like dictionary into FlatBuffers bytes."""
    header = msg.get("header", {})
    stamp = header.get("stamp", {})
    pose_dict = msg.get("pose", {})
    position_dict = pose_dict.get("position", {})
    orientation_dict = pose_dict.get("orientation", {})

    frame_id_offset = builder.CreateString(str(header.get("frame_id", "")))

    # Build Vector3 (position)
    Vector3.Start(builder)
    Vector3.AddX(builder, float(position_dict.get("x", 0.0)))
    Vector3.AddY(builder, float(position_dict.get("y", 0.0)))
    Vector3.AddZ(builder, float(position_dict.get("z", 0.0)))
    position_offset = Vector3.End(builder)

    # Build Quaternion (orientation)
    Quaternion.Start(builder)
    Quaternion.AddX(builder, float(orientation_dict.get("x", 0.0)))
    Quaternion.AddY(builder, float(orientation_dict.get("y", 0.0)))
    Quaternion.AddZ(builder, float(orientation_dict.get("z", 0.0)))
    Quaternion.AddW(builder, float(orientation_dict.get("w", 1.0)))
    orientation_offset = Quaternion.End(builder)

    # Build Pose
    Pose.Start(builder)
    Pose.AddPosition(builder, position_offset)
    Pose.AddOrientation(builder, orientation_offset)
    pose_offset = Pose.End(builder)

    sec = int(stamp.get("sec", 0))
    nsec = int(stamp.get("nsec", 0))

    # Build PoseInFrame
    PoseInFrame.Start(builder)
    PoseInFrame.AddTimestamp(builder, Time.CreateTime(builder, sec, nsec))
    PoseInFrame.AddFrameId(builder, frame_id_offset)
    PoseInFrame.AddPose(builder, pose_offset)
    root = PoseInFrame.End(builder)
    builder.Finish(root)

    encoded = bytes(builder.Output())
    builder.Clear()
    return encoded


DATA_TYPE_AND_MSGDEF_TEXT = {}


def get_full_definition(
    package_name: str, interface_name: str, seen_interfaces: Optional[Set[str]] = None
):
    if seen_interfaces is None:
        seen_interfaces = set()

    interface_key = f"{package_name}/msg/{interface_name}"
    if interface_key in seen_interfaces:
        return ""
    seen_interfaces.add(interface_key)

    msg_path = get_interface_path(interface_key)

    with open(msg_path, "r", encoding="utf-8") as f:
        main_content = f.read().strip()

    parsed_msg = parse_message_file(package_name, msg_path)

    sub_definitions = []
    field: Field
    for field in parsed_msg.fields:
        if not field.type.is_primitive_type():
            dep_pkg = field.type.pkg_name
            dep_msg = field.type.type
            dep_def = get_full_definition(dep_pkg, dep_msg, seen_interfaces)
            if dep_def:
                header = f"\n\n{'=' * 80}\nMSG: {dep_pkg}/{dep_msg}\n"
                sub_definitions.append(header + dep_def)

    return main_content + "".join(sub_definitions)


def get_datatype_and_msgdef_text(msg) -> Tuple[str, str]:
    """Get message datatype and its .msg definition text.
    Args:
        msg: ROS message instance or class.
    Returns:
        tuple: (datatype string, msg definition string)
    """
    if not isinstance(msg, type):
        msg_cls = type(msg)
    else:
        msg_cls = msg
    CACHE = DATA_TYPE_AND_MSGDEF_TEXT
    if msg_cls in CACHE:
        return CACHE[msg_cls]

    # Extract canonical datatype: pkg/msg/Type
    module_parts = msg_cls.__module__.split(".")
    if len(module_parts) >= 3 and module_parts[-2] == "msg":
        package = module_parts[-3]
        msg_name = msg_cls.__name__
        msg_type = f"{package}/msg/{msg_name}"
    else:
        raise ValueError(f"Cannot determine ROS2 message type from {msg_cls}")

    clean_text = get_full_definition(package, msg_name)
    CACHE[msg_cls] = (msg_type, clean_text)
    return msg_type, clean_text


def generate_pose_data(num_frames):
    """Pre-generate pose data so both writers use identical inputs."""
    data = []
    for i in range(num_frames):
        t_sec = i
        t_nsec = (i * 1000) % 1_000_000_000
        timestamp_ns = t_sec * 1_000_000_000 + t_nsec
        angle = 2.0 * math.pi * i / num_frames
        x = math.cos(angle) * 5.0
        y = math.sin(angle) * 5.0
        z = float(i) * 0.01
        qz = math.sin(angle / 2.0)
        qw = math.cos(angle / 2.0)
        data.append((t_sec, t_nsec, timestamp_ns, x, y, z, qz, qw))
    return data


def write_ros2(output_path, pose_data):
    """Write PoseStamped messages using ROS2 CDR encoding, return elapsed time."""
    writer = Writer(output_path)
    writer.start()

    ros2_msg_type, ros2_msgdef = get_datatype_and_msgdef_text(PoseStamped)
    ros2_schema_id = writer.register_schema(
        name=ros2_msg_type,
        encoding="ros2msg",
        data=ros2_msgdef.encode("utf-8"),
    )
    ros2_channel_id = writer.register_channel(
        topic="/pose_stamped",
        message_encoding="cdr",
        schema_id=ros2_schema_id,
    )

    t0 = time.perf_counter()
    for t_sec, t_nsec, timestamp_ns, x, y, z, qz, qw in pose_data:
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp.sec = t_sec
        pose_stamped.header.stamp.nanosec = t_nsec
        pose_stamped.header.frame_id = "map"
        pose_stamped.pose.position.x = x
        pose_stamped.pose.position.y = y
        pose_stamped.pose.position.z = z
        pose_stamped.pose.orientation.x = 0.0
        pose_stamped.pose.orientation.y = 0.0
        pose_stamped.pose.orientation.z = qz
        pose_stamped.pose.orientation.w = qw

        ros2_data = serialize_message(pose_stamped)
        writer.add_message(
            channel_id=ros2_channel_id,
            log_time=timestamp_ns,
            data=ros2_data,
            publish_time=timestamp_ns,
        )
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def write_ros2_array_from_list(output_path, pose_data):
    """Write Float32MultiArray messages using ROS2 CDR encoding, return elapsed time."""
    writer = Writer(output_path)
    writer.start()

    ros2_msg_type, ros2_msgdef = get_datatype_and_msgdef_text(Float32MultiArray)
    ros2_schema_id = writer.register_schema(
        name=ros2_msg_type,
        encoding="ros2msg",
        data=ros2_msgdef.encode("utf-8"),
    )
    pos_channel_id = writer.register_channel(
        topic="/position", message_encoding="cdr", schema_id=ros2_schema_id
    )
    ori_channel_id = writer.register_channel(
        topic="/orientation", message_encoding="cdr", schema_id=ros2_schema_id
    )

    t0 = time.perf_counter()
    for t_sec, t_nsec, timestamp_ns, x, y, z, qz, qw in pose_data:
        pos_msg = Float32MultiArray(data=[x, y, z])
        ori_msg = Float32MultiArray(data=[0.0, 0.0, qz, qw])

        pos_data = serialize_message(pos_msg)
        ori_data = serialize_message(ori_msg)

        writer.add_message(pos_channel_id, timestamp_ns, pos_data, timestamp_ns)
        writer.add_message(ori_channel_id, timestamp_ns, ori_data, timestamp_ns)
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def write_ros2_array_from_ndarray(output_path, pose_data):
    """Write Float32MultiArray messages using ROS2 CDR encoding, return elapsed time."""
    writer = Writer(output_path)
    writer.start()

    ros2_msg_type, ros2_msgdef = get_datatype_and_msgdef_text(Float32MultiArray)
    ros2_schema_id = writer.register_schema(
        name=ros2_msg_type,
        encoding="ros2msg",
        data=ros2_msgdef.encode("utf-8"),
    )
    pos_channel_id = writer.register_channel(
        topic="/position", message_encoding="cdr", schema_id=ros2_schema_id
    )
    ori_channel_id = writer.register_channel(
        topic="/orientation", message_encoding="cdr", schema_id=ros2_schema_id
    )

    # Pre-convert to numpy arrays before timing
    np_data = [
        (
            timestamp_ns,
            np.array([x, y, z], dtype=np.float32),
            np.array([0.0, 0.0, qz, qw], dtype=np.float32),
        )
        for _, _, timestamp_ns, x, y, z, qz, qw in pose_data
    ]

    t0 = time.perf_counter()
    for timestamp_ns, pos_arr, ori_arr in np_data:
        pos_msg = Float32MultiArray(data=pos_arr.tolist())
        ori_msg = Float32MultiArray(data=ori_arr.tolist())

        pos_data = serialize_message(pos_msg)
        ori_data = serialize_message(ori_msg)

        writer.add_message(pos_channel_id, timestamp_ns, pos_data, timestamp_ns)
        writer.add_message(ori_channel_id, timestamp_ns, ori_data, timestamp_ns)
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def write_flb(output_path, pose_data):
    """Write PoseInFrame messages using FlatBuffers encoding, return elapsed time."""
    writer = Writer(output_path)
    writer.start()

    flb_schema_id = writer.register_schema(
        name="foxglove.PoseInFrame",
        encoding=SchemaEncoding.Flatbuffer,
        data=get_schema("PoseInFrame"),
    )
    flb_channel_id = writer.register_channel(
        topic="/pose_in_frame",
        message_encoding=MessageEncoding.Flatbuffer,
        schema_id=flb_schema_id,
    )

    builder = flatbuffers.Builder(1024)

    t0 = time.perf_counter()
    for t_sec, t_nsec, timestamp_ns, x, y, z, qz, qw in pose_data:
        pose_dict = {
            "header": {
                "frame_id": "map",
                "stamp": {"sec": t_sec, "nsec": t_nsec},
            },
            "pose": {
                "position": {"x": x, "y": y, "z": z},
                "orientation": {"x": 0.0, "y": 0.0, "z": qz, "w": qw},
            },
        }
        flb_data = encode_pose_in_frame_dict(builder, pose_dict)
        writer.add_message(
            channel_id=flb_channel_id,
            log_time=timestamp_ns,
            data=flb_data,
            publish_time=timestamp_ns,
        )
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def write_float_array_from_list(output_path, pose_data):
    """Write FloatArray from list (position + orientation as separate channels)."""
    writer = Writer(output_path)
    writer.start()

    schema_id = writer.register_schema(
        name="airbot_fbs.FloatArray",
        encoding=SchemaEncoding.Flatbuffer,
        data=get_airbot_fbs_tuple(FloatArray)[1],
    )
    pos_channel_id = writer.register_channel(
        topic="/position",
        message_encoding=MessageEncoding.Flatbuffer,
        schema_id=schema_id,
    )
    ori_channel_id = writer.register_channel(
        topic="/orientation",
        message_encoding=MessageEncoding.Flatbuffer,
        schema_id=schema_id,
    )

    builder = flatbuffers.Builder(1024)

    t0 = time.perf_counter()
    for t_sec, t_nsec, timestamp_ns, x, y, z, qz, qw in pose_data:
        pos_data = add_float_array(builder, [x, y, z])
        writer.add_message(pos_channel_id, timestamp_ns, pos_data, timestamp_ns)

        ori_data = add_float_array(builder, [0.0, 0.0, qz, qw])
        writer.add_message(ori_channel_id, timestamp_ns, ori_data, timestamp_ns)
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def write_float_array_from_ndarray(output_path, pose_data):
    """Write FloatArray from ndarray (position + orientation as separate channels)."""
    writer = Writer(output_path)
    writer.start()

    schema_id = writer.register_schema(
        name="airbot_fbs.FloatArray",
        encoding=SchemaEncoding.Flatbuffer,
        data=get_airbot_fbs_tuple(FloatArray)[1],
    )
    pos_channel_id = writer.register_channel(
        topic="/position",
        message_encoding=MessageEncoding.Flatbuffer,
        schema_id=schema_id,
    )
    ori_channel_id = writer.register_channel(
        topic="/orientation",
        message_encoding=MessageEncoding.Flatbuffer,
        schema_id=schema_id,
    )

    builder = flatbuffers.Builder(1024)

    # Pre-convert to numpy arrays before timing
    np_data = [
        (
            timestamp_ns,
            np.array([x, y, z], dtype=np.float32),
            np.array([0.0, 0.0, qz, qw], dtype=np.float32),
        )
        for _, _, timestamp_ns, x, y, z, qz, qw in pose_data
    ]

    t0 = time.perf_counter()
    for timestamp_ns, pos_arr, ori_arr in np_data:
        pos_data = add_float_array(builder, pos_arr)
        writer.add_message(pos_channel_id, timestamp_ns, pos_data, timestamp_ns)

        ori_data = add_float_array(builder, ori_arr)
        writer.add_message(ori_channel_id, timestamp_ns, ori_data, timestamp_ns)
    elapsed = time.perf_counter() - t0

    writer.finish()
    return elapsed


def main():
    import os

    num_frames = 500 * 100
    ros2_path = "data/test_write_ros2.mcap"
    ros2_array_list_path = "data/test_write_ros2_array_list.mcap"
    ros2_array_ndarray_path = "data/test_write_ros2_array_ndarray.mcap"
    flb_path = "data/test_write_flb.mcap"
    farray_list_path = "data/test_write_farray_list.mcap"
    farray_ndarray_path = "data/test_write_farray_ndarray.mcap"

    pose_data = generate_pose_data(num_frames)

    ros2_time = write_ros2(ros2_path, pose_data)
    ros2_array_list_time = write_ros2_array_from_list(ros2_array_list_path, pose_data)
    ros2_array_ndarray_time = write_ros2_array_from_ndarray(
        ros2_array_ndarray_path, pose_data
    )
    flb_time = write_flb(flb_path, pose_data)
    farray_list_time = write_float_array_from_list(farray_list_path, pose_data)
    farray_ndarray_time = write_float_array_from_ndarray(farray_ndarray_path, pose_data)

    ros2_size = os.path.getsize(ros2_path)
    ros2_array_list_size = os.path.getsize(ros2_array_list_path)
    ros2_array_ndarray_size = os.path.getsize(ros2_array_ndarray_path)
    flb_size = os.path.getsize(flb_path)
    farray_list_size = os.path.getsize(farray_list_path)
    farray_ndarray_size = os.path.getsize(farray_ndarray_path)

    # Print and save results
    W = 18  # width of the name column
    header = f"{'':>{W}s} {'Time (ms)':>12s} {'Time Ratio':>12s} {'Size (KB)':>12s} {'Size Ratio':>12s}"
    rows = [
        ("ROS2",              ros2_time,               ros2_size),
        ("ROS2 Array(list)",  ros2_array_list_time,    ros2_array_list_size),
        ("ROS2 Array(ndarr)", ros2_array_ndarray_time, ros2_array_ndarray_size),
        ("FLB",               flb_time,                flb_size),
        ("FArray(list)",      farray_list_time,        farray_list_size),
        ("FArray(ndarr)",     farray_ndarray_time,     farray_ndarray_size),
    ]

    def fmt_row(name, t, s):
        return (
            f"{name:>{W}s} {t * 1000:>12.2f} {t / ros2_time:>12.2f}"
            f" {s / 1024:>12.2f} {s / ros2_size:>12.2f}"
        )

    lines = [f"Frames: {num_frames}", header] + [fmt_row(*r) for r in rows]
    print("\n".join(lines))

    with open("data/benchmark_results.txt", "w") as f:
        f.write("\n".join(lines) + "\n")

if __name__ == "__main__":
    main()
