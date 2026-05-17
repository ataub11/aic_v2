#!/usr/bin/env python3
"""
Extract SC port and arm start positions from a Trial 3 bag.

Run from INSIDE distrobox with pixi activated:
  cd /home/ataub/Repos/aic_v2
  pixi run python3 extract_sc_pose.py

Outputs:
  - ARM start TCP pose (from first /aic_controller/controller_state message)
  - SC port position (from /scoring/tf or /tf, looking for sc_port frames)
  - Camera TF for center_camera/optical at start time
"""

import sys
import math

BAG_PATH = "/home/ataub/aic_results/bag_trial_3_20260514_092628_861/bag_trial_3_20260514_092628_861_0.mcap"

try:
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError:
    print("rclpy not available — run inside distrobox with pixi")
    sys.exit(1)

try:
    from mcap_ros2.reader import read_bag_messages
except ImportError:
    try:
        from rosbags.rosbag2 import Reader
        from rosbags.serde import deserialize_cdr
        USE_ROSBAGS = True
    except ImportError:
        print("Neither mcap_ros2 nor rosbags available")
        sys.exit(1)
    else:
        USE_ROSBAGS = False
else:
    USE_ROSBAGS = False


def quat_to_rpy(x, y, z, w):
    """Convert quaternion to RPY (roll, pitch, yaw) in degrees."""
    roll = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = math.asin(2*(w*y - z*x))
    yaw = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def main():
    print(f"Reading bag: {BAG_PATH}")

    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    typestore = get_typestore(Stores.ROS2_KILTED)

    arm_start = None
    sc_port_tfs = {}
    cam_tf = None
    first_ts = None

    with Reader(BAG_PATH) as reader:
        connections = {c.topic: c for c in reader.connections}
        print(f"Available topics: {list(connections.keys())}")

        for topic in ["/scoring/tf", "/tf", "/tf_static"]:
            if topic in connections:
                print(f"  Topic {topic}: {connections[topic].msgtype}")

        for conn, timestamp, rawdata in reader.messages():
            if first_ts is None:
                first_ts = timestamp

            topic = conn.topic

            # Get arm start position from first controller_state message
            if topic == "/aic_controller/controller_state" and arm_start is None:
                try:
                    msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
                    tcp = msg.tcp_pose
                    p = tcp.position
                    o = tcp.orientation
                    r, p2, y = quat_to_rpy(o.x, o.y, o.z, o.w)
                    arm_start = {
                        "x": p.x, "y": p.y, "z": p.z,
                        "ox": o.x, "oy": o.y, "oz": o.z, "ow": o.w,
                        "roll_deg": r, "pitch_deg": p2, "yaw_deg": y,
                        "ts": timestamp,
                    }
                    print(f"\n=== ARM START (first controller_state at t={timestamp}) ===")
                    print(f"  TCP position: ({p.x:.4f}, {p.y:.4f}, {p.z:.4f})")
                    print(f"  TCP orient (xyzw): ({o.x:.4f}, {o.y:.4f}, {o.z:.4f}, {o.w:.4f})")
                    print(f"  TCP RPY: roll={r:.1f}° pitch={p2:.1f}° yaw={y:.1f}°")
                except Exception as e:
                    print(f"  Error decoding controller_state: {e}")

            # Get TF frames from /scoring/tf and /tf
            if topic in ("/scoring/tf", "/tf", "/tf_static"):
                try:
                    msg = typestore.deserialize_cdr(rawdata, conn.msgtype)
                    for tf in msg.transforms:
                        frame_id = tf.header.frame_id
                        child_id = tf.child_frame_id
                        key = f"{frame_id} -> {child_id}"

                        # Look for SC port frames
                        if "sc" in child_id.lower() or "sc" in frame_id.lower():
                            if key not in sc_port_tfs:
                                t = tf.transform.translation
                                r = tf.transform.rotation
                                sc_port_tfs[key] = {
                                    "x": t.x, "y": t.y, "z": t.z,
                                    "ox": r.x, "oy": r.y, "oz": r.z, "ow": r.w,
                                    "ts": timestamp,
                                }

                        # Look for camera TF
                        if "center_camera" in child_id.lower() or "camera" in child_id.lower():
                            if "optical" in child_id.lower() and cam_tf is None:
                                t = tf.transform.translation
                                r = tf.transform.rotation
                                cam_tf = {
                                    "frame_id": frame_id,
                                    "child_id": child_id,
                                    "x": t.x, "y": t.y, "z": t.z,
                                    "ox": r.x, "oy": r.y, "oz": r.z, "ow": r.w,
                                }

                except Exception as e:
                    pass

            # Stop after 5 seconds of data
            if first_ts is not None and (timestamp - first_ts) > 5e9:
                break

    print("\n=== SC-RELATED TF FRAMES ===")
    for key, val in sc_port_tfs.items():
        print(f"  {key}:")
        print(f"    position: ({val['x']:.4f}, {val['y']:.4f}, {val['z']:.4f})")
        print(f"    orient (xyzw): ({val['ox']:.4f}, {val['oy']:.4f}, {val['oz']:.4f}, {val['ow']:.4f})")

    if arm_start and sc_port_tfs:
        ax, ay, az = arm_start["x"], arm_start["y"], arm_start["z"]
        print("\n=== SC PORT OFFSET FROM ARM START ===")
        for key, val in sc_port_tfs.items():
            dx = val["x"] - ax
            dy = val["y"] - ay
            dz = val["z"] - az
            dist = math.sqrt(dx**2 + dy**2 + dz**2)
            dist_xy = math.sqrt(dx**2 + dy**2)
            angle_deg = math.degrees(math.atan2(dy, dx))
            print(f"  {key}:")
            print(f"    3D offset from arm: ({dx:.4f}, {dy:.4f}, {dz:.4f})")
            print(f"    3D distance: {dist:.4f}m ({dist*100:.1f}cm)")
            print(f"    XY distance: {dist_xy:.4f}m ({dist_xy*100:.1f}cm)")
            print(f"    XY angle (world): {angle_deg:.1f}°")

    if cam_tf:
        print(f"\n=== CENTER CAMERA TF ===")
        print(f"  {cam_tf['frame_id']} -> {cam_tf['child_id']}")
        print(f"  position: ({cam_tf['x']:.4f}, {cam_tf['y']:.4f}, {cam_tf['z']:.4f})")
        print(f"  orient (xyzw): ({cam_tf['ox']:.4f}, {cam_tf['oy']:.4f}, {cam_tf['oz']:.4f}, {cam_tf['ow']:.4f})")


if __name__ == "__main__":
    main()
