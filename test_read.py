import time
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from mcap.reader import make_reader
from mcap_data_loader.schemas.airbot_fbs import FloatArray
from foxglove_schemas_flatbuffer import PoseInFrame
import numpy as np
from typing import Any


def decode_ros2(schema, message):
    msg_type = get_message(schema.name)
    ros_msg = deserialize_message(message.data, msg_type)
    return ros_msg


def encode_ros2(schema, ros_msg):
    msg_type = get_message(schema.name)
    return msg_type.serialize(ros_msg)


def decode_pose_in_frame_dict(buffer: bytes) -> dict[str, Any]:
    """Decode FlatBuffers bytes into a PoseInFrame-like dictionary."""
    message = PoseInFrame.PoseInFrame.GetRootAs(buffer, 0)
    stamp = message.Timestamp()
    frame_id = message.FrameId()
    pose = message.Pose()

    position = pose.Position() if pose is not None else None
    orientation = pose.Orientation() if pose is not None else None

    return {
        "header": {
            "frame_id": frame_id.decode("utf-8")
            if isinstance(frame_id, (bytes, bytearray))
            else (frame_id or ""),
            "stamp": {
                "sec": 0 if stamp is None else (stamp.Sec()),
                "nsec": 0 if stamp is None else (stamp.Nsec()),
            },
        },
        "pose": {
            "position": {
                "x": 0.0 if position is None else (position.X()),
                "y": 0.0 if position is None else (position.Y()),
                "z": 0.0 if position is None else (position.Z()),
            },
            "orientation": {
                "x": 0.0 if orientation is None else (orientation.X()),
                "y": 0.0 if orientation is None else (orientation.Y()),
                "z": 0.0 if orientation is None else (orientation.Z()),
                "w": 1.0 if orientation is None else (orientation.W()),
            },
        },
    }


def decode_pose_in_frame_dict_partial(buffer: bytes) -> dict[str, Any]:
    """Decode FlatBuffers bytes into a PoseInFrame-like dictionary."""
    message = PoseInFrame.PoseInFrame.GetRootAs(buffer, 0)
    pose = message.Pose()
    position = pose.Position() if pose is not None else None

    if position is None:
        raise ValueError("Pose or position is missing in the FlatBuffers message")

    return {
        "pose": {
            "position": {"x": position.X(), "y": position.Y(), "z": position.Z()},
        },
    }


def decode_flb_array(data: bytes) -> np.ndarray:
    """Decode a FloatArray FlatBuffers message."""
    fb = FloatArray.FloatArray.GetRootAs(data, 0)
    return fb.ValuesAsNumpy()


def read_ros2(mcap_path):
    """Read and decode ROS2 messages, return elapsed time and message count."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            msg = decode_ros2(schema, message)
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count


def read_ros2_array(mcap_path):
    """Read and decode ROS2 Float32MultiArray messages, return elapsed time and message count."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            msg = decode_ros2(schema, message)
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count


def read_ros2_array_to_ndarray(mcap_path):
    """Read, decode ROS2 Float32MultiArray and convert to ndarray, return elapsed time and message count."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            msg = decode_ros2(schema, message)
            arr = np.array(msg.data, dtype=np.float32)
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count


def read_flb(mcap_path):
    """Read and decode FlatBuffers PoseInFrame messages, return elapsed time and message count."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            msg = decode_pose_in_frame_dict(message.data)
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count



def read_flb_zero_copy(mcap_path):
    """Read FlatBuffers PoseInFrame with zero-copy field access (no dict construction)."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            msg = PoseInFrame.PoseInFrame.GetRootAs(message.data, 0)
            pose = msg.Pose()
            x = pose.Position().X()
            y = pose.Position().Y()
            z = pose.Position().Z()
            qx = pose.Orientation().X()
            qy = pose.Orientation().Y()
            qz = pose.Orientation().Z()
            qw = pose.Orientation().W()
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count

def read_float_array(mcap_path):
    """Read and decode FloatArray messages, return elapsed time and message count."""
    count = 0
    t0 = time.perf_counter()
    with open(mcap_path, "rb") as f:
        reader = make_reader(f)
        for schema, channel, message in reader.iter_messages():
            arr = decode_flb_array(message.data)
            count += 1
    elapsed = time.perf_counter() - t0
    return elapsed, count


def main():
    ros2_path = "data/test_write_ros2.mcap"
    ros2_array_list_path = "data/test_write_ros2_array_list.mcap"
    flb_path = "data/test_write_flb.mcap"
    farray_list_path = "data/test_write_farray_list.mcap"

    ros2_time, ros2_count = read_ros2(ros2_path)
    ros2_array_time, ros2_array_count = read_ros2_array(ros2_array_list_path)
    ros2_array_ndarray_time, ros2_array_ndarray_count = read_ros2_array_to_ndarray(
        ros2_array_list_path
    )
    flb_time, flb_count = read_flb(flb_path)
    flb_partial_time, flb_partial_count = read_flb(flb_path)
    flb_zc_time, flb_zc_count = read_flb_zero_copy(flb_path)
    farray_time, farray_count = read_float_array(farray_list_path)

    W = 22  # width of the name column
    header = f"{'':>{W}s} {'Messages':>10s} {'Time (ms)':>12s} {'Time Ratio':>12s}"
    rows = [
        ("ROS2", ros2_time, ros2_count),
        ("ROS2 Array", ros2_array_time, ros2_array_count),
        ("ROS2 Array->ndarray", ros2_array_ndarray_time, ros2_array_ndarray_count),
        ("FLB", flb_time, flb_count),
        ("FLB Partial", flb_partial_time, flb_partial_count),
        ("FLB ZeroCopy", flb_zc_time, flb_zc_count),
        ("FArray", farray_time, farray_count),
        ("FArray Partial", farray_time / 2, farray_count // 2),
    ]

    def fmt_row(name, t, cnt):
        return f"{name:>{W}s} {cnt:>10d} {t * 1000:>12.2f} {t / ros2_time:>12.2f}"

    lines = [header] + [fmt_row(*r) for r in rows]
    print("\n".join(lines))

    with open("data/benchmark_read_results.txt", "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
