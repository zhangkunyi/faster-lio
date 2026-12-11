#!/usr/bin/python3
"""Read a bag once and publish its final active map and paths for RViz."""

import argparse
import bisect
import os

import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import Point
from genpy.dynamic import generate_dynamic
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import ColorRGBA, Header
from quadrotor_msgs.msg import PositionCommand
from visualization_msgs.msg import Marker, MarkerArray


POS_CMD_TOPIC = "/planning/pos_cmd"
CLOUD_TOPIC = "/laserMapping/cloud_registered"
ODOM_TOPIC = "/ekf_fuser/odom"


def stamp_seconds(stamp):
    return stamp.secs + stamp.nsecs * 1e-9


def active_intervals(bag, velocity_eps):
    connection = next(
        (c for c in bag._get_connections() if c.topic == POS_CMD_TOPIC), None
    )
    if connection is None:
        raise RuntimeError("bag 中没有 %s" % POS_CMD_TOPIC)
    msg_type = generate_dynamic(connection.datatype, connection.msg_def)[
        connection.datatype
    ]
    intervals = []
    command_path = []
    active_start = None
    for _, raw_info, timestamp in bag.read_messages(topics=[POS_CMD_TOPIC], raw=True):
        message = msg_type().deserialize(raw_info[1])
        t = stamp_seconds(timestamp)
        velocity = message.velocity
        active = max(abs(velocity.x), abs(velocity.y), abs(velocity.z)) > velocity_eps
        if active:
            if active_start is None:
                active_start = t
        elif active_start is not None:
            if active_start < t:
                intervals.append((active_start, t))
            active_start = None
    if active_start is not None:
        intervals.append((active_start, None))
    if not intervals:
        raise RuntimeError("没有速度命令非零的时间段")
    return intervals, command_path


def in_interval(timestamp, intervals, starts):
    t = stamp_seconds(timestamp)
    index = bisect.bisect_right(starts, t) - 1
    if index < 0:
        return False
    end = intervals[index][1]
    return end is None or t < end


def collect(bag, intervals, scan_stride, max_points):
    starts = [start for start, _ in intervals]
    cloud_chunks = []
    odom_samples = []
    command_samples = []
    frame_id = "world"

    for topic, message, timestamp in bag.read_messages(
        topics=[CLOUD_TOPIC, ODOM_TOPIC, POS_CMD_TOPIC]
    ):
        if not in_interval(timestamp, intervals, starts):
            continue
        if topic == CLOUD_TOPIC:
            points = list(
                point_cloud2.read_points(
                    message, field_names=("x", "y", "z"), skip_nans=True
                )
            )
            if points:
                cloud_chunks.append(np.asarray(points, dtype="float32")[::scan_stride])
                frame_id = message.header.frame_id or frame_id
        elif topic == ODOM_TOPIC:
            frame_id = message.header.frame_id or frame_id
            velocity = message.twist.twist.linear
            speed = (velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2) ** 0.5
            odom_samples.append((message.pose.pose.position, speed))
        else:
            frame_id = message.header.frame_id or frame_id
            velocity = message.velocity
            speed = (velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2) ** 0.5
            command_samples.append((message.position, speed))

    if cloud_chunks:
        cloud = np.concatenate(cloud_chunks, axis=0)
        if len(cloud) > max_points:
            cloud = cloud[::int(np.ceil(len(cloud) / float(max_points)))]
    else:
        cloud = np.empty((0, 3), dtype="float32")
    return cloud, odom_samples, command_samples, frame_id


def speed_color(speed, speed_max):
    fraction = min(max(speed / speed_max, 0.0), 1.0)
    return (1.0, 1.0 - fraction, 0.0, 1.0)


def trajectory_marker(samples, namespace, marker_id, point_size, frame_id, speed_max):
    marker = Marker()
    marker.header.frame_id = frame_id
    marker.header.stamp = rospy.Time.now()
    marker.ns = namespace
    marker.id = marker_id
    marker.type = Marker.SPHERE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = point_size
    marker.scale.y = point_size
    marker.scale.z = point_size
    marker.lifetime = rospy.Duration(0)
    for position, speed in samples:
        point = Point()
        point.x = position.x
        point.y = position.y
        point.z = position.z
        marker.points.append(point)
        color = ColorRGBA()
        color.r, color.g, color.b, color.a = speed_color(speed, speed_max)
        marker.colors.append(color)
    return marker


def publish(cloud, odom_samples, command_samples, frame_id, speed_max):
    cloud_pub = rospy.Publisher(
        "/planning/final_cloud_map", PointCloud2, queue_size=1, latch=True
    )
    trajectory_pub = rospy.Publisher(
        "/planning/final_trajectory_markers", MarkerArray, queue_size=1, latch=True
    )
    rospy.sleep(0.5)

    cloud_header = Header()
    cloud_header.stamp = rospy.Time.now()
    cloud_header.frame_id = frame_id
    cloud_pub.publish(point_cloud2.create_cloud_xyz32(cloud_header, cloud.tolist()))

    trajectories = MarkerArray()
    trajectories.markers.append(
        trajectory_marker(odom_samples, "real_traj", 1, 0.32, frame_id, speed_max)
    )
    trajectories.markers.append(
        trajectory_marker(command_samples, "commanded_traj", 2, 0.15, frame_id, speed_max)
    )
    trajectory_pub.publish(trajectories)
    return len(cloud), len(odom_samples), len(command_samples)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("--velocity-eps", type=float, default=0.0)
    parser.add_argument("--scan-stride", type=int, default=2)
    parser.add_argument("--max-points", type=int, default=700000)
    parser.add_argument("--speed-max", type=float, default=5.0)
    args, _ = parser.parse_known_args()
    if args.scan_stride < 1 or args.max_points < 1 or args.speed_max <= 0:
        parser.error("--scan-stride、--max-points 和 --speed-max 必须为正数")
    if not os.path.isfile(args.bag):
        parser.error("bag 文件不存在: %s" % args.bag)

    rospy.init_node("publish_final_bag_visualization")
    with rosbag.Bag(args.bag, "r") as bag:
        intervals, _ = active_intervals(bag, args.velocity_eps)
        cloud, odom_poses, command_poses, frame_id = collect(
            bag, intervals, args.scan_stride, args.max_points
        )
    counts = publish(cloud, odom_poses, command_poses, frame_id, args.speed_max)
    rospy.loginfo(
        "final visualization published: cloud=%d odom=%d command=%d intervals=%d",
        counts[0], counts[1], counts[2], len(intervals)
    )
    rospy.spin()


if __name__ == "__main__":
    main()
