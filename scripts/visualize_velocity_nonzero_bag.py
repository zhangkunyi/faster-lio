#!/usr/bin/env python3
"""Visualize the explored map and paths during non-zero velocity commands."""

import argparse
import bisect
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rosbag
from genpy.dynamic import generate_dynamic
from sensor_msgs import point_cloud2


POS_CMD_TOPIC = "/planning/pos_cmd"
CLOUD_TOPIC = "/laserMapping/cloud_registered"
ODOM_TOPIC = "/ekf_fuser/odom"


def stamp_seconds(stamp):
    return stamp.secs + stamp.nsecs * 1e-9


def load_pos_cmd_type(bag):
    connection = next(
        (c for c in bag._get_connections() if c.topic == POS_CMD_TOPIC), None
    )
    if connection is None:
        raise RuntimeError("bag 中没有 %s" % POS_CMD_TOPIC)
    return generate_dynamic(connection.datatype, connection.msg_def)[connection.datatype]


def get_active_intervals(bag, msg_type, velocity_eps):
    intervals = []
    command_path = []
    active_start = None
    for _, raw_info, timestamp in bag.read_messages(topics=[POS_CMD_TOPIC], raw=True):
        message = msg_type().deserialize(raw_info[1])
        t = stamp_seconds(timestamp)
        velocity = message.velocity
        active = max(abs(velocity.x), abs(velocity.y), abs(velocity.z)) > velocity_eps
        if active:
            command_path.append(
                (message.position.x, message.position.y, message.position.z, t)
            )
            if active_start is None:
                active_start = t
        elif active_start is not None:
            if active_start < t:
                intervals.append((active_start, t))
            active_start = None
    if active_start is not None:
        intervals.append((active_start, None))
    if not intervals:
        raise RuntimeError("没有找到速度命令非零的时间段")
    return intervals, np.asarray(command_path, dtype=np.float64)


def in_active_interval(t, intervals, starts):
    index = bisect.bisect_right(starts, t) - 1
    if index < 0:
        return False
    end = intervals[index][1]
    return end is None or t < end


def read_active_data(bag, intervals, command_path, max_points, scan_stride):
    starts = [start for start, _ in intervals]
    cloud_chunks = []
    odom_path = []
    active_cloud_messages = 0
    active_odom_messages = 0

    for topic, message, timestamp in bag.read_messages(
        topics=[CLOUD_TOPIC, ODOM_TOPIC]
    ):
        if not in_active_interval(stamp_seconds(timestamp), intervals, starts):
            continue
        if topic == CLOUD_TOPIC:
            points = []
            for point in point_cloud2.read_points(
                message, field_names=("x", "y", "z"), skip_nans=True
            ):
                points.append(point)
            if points:
                cloud = np.asarray(points, dtype=np.float32)
                cloud = cloud[::scan_stride]
                cloud_chunks.append(cloud)
                active_cloud_messages += 1
        else:
            position = message.pose.pose.position
            odom_path.append((position.x, position.y, position.z))
            active_odom_messages += 1

    if cloud_chunks:
        cloud = np.concatenate(cloud_chunks, axis=0)
        if len(cloud) > max_points:
            stride = int(np.ceil(len(cloud) / float(max_points)))
            cloud = cloud[::stride]
    else:
        cloud = np.empty((0, 3), dtype=np.float32)
    odom = np.asarray(odom_path, dtype=np.float64).reshape((-1, 3))
    return cloud, odom, active_cloud_messages, active_odom_messages


def equalize_3d_axes(axis, points):
    if len(points) == 0:
        return
    mins = points.min(axis=0)
    maxs = points.max(axis=0)
    center = (mins + maxs) / 2.0
    radius = max(float((maxs - mins).max()) / 2.0, 1.0)
    axis.set_xlim(center[0] - radius, center[0] + radius)
    axis.set_ylim(center[1] - radius, center[1] + radius)
    axis.set_zlim(center[2] - radius, center[2] + radius)


def plot_result(cloud, odom, command_path, intervals, output_path, title):
    fig = plt.figure(figsize=(16, 8), constrained_layout=True)
    axis_3d = fig.add_subplot(1, 2, 1, projection="3d")
    axis_xy = fig.add_subplot(1, 2, 2)

    if len(cloud):
        axis_3d.scatter(
            cloud[:, 0], cloud[:, 1], cloud[:, 2], s=0.15, c=cloud[:, 2],
            cmap="viridis", alpha=0.7, linewidths=0, label="cloud_registered"
        )
        axis_xy.scatter(
            cloud[:, 0], cloud[:, 1], s=0.15, c=cloud[:, 2],
            cmap="viridis", alpha=0.55, linewidths=0, label="cloud_registered"
        )
    if len(odom):
        axis_3d.plot(odom[:, 0], odom[:, 1], odom[:, 2], "r-", lw=1.8, label="odom")
        axis_xy.plot(odom[:, 0], odom[:, 1], "r-", lw=1.8, label="odom")
        axis_3d.scatter(*odom[0], c="lime", s=35, label="start")
        axis_3d.scatter(*odom[-1], c="red", s=35, label="end")
        axis_xy.scatter(odom[0, 0], odom[0, 1], c="lime", s=35, label="start")
        axis_xy.scatter(odom[-1, 0], odom[-1, 1], c="red", s=35, label="end")
    if len(command_path):
        axis_3d.plot(
            command_path[:, 0], command_path[:, 1], command_path[:, 2],
            "--", color="orange", lw=1.3, label="pos_cmd path"
        )
        axis_xy.plot(
            command_path[:, 0], command_path[:, 1],
            "--", color="orange", lw=1.3, label="pos_cmd path"
        )

    axis_3d.set_title("3D map and paths")
    axis_3d.set_xlabel("X [m]")
    axis_3d.set_ylabel("Y [m]")
    axis_3d.set_zlabel("Z [m]")
    equalize_3d_axes(axis_3d, cloud if len(cloud) else odom)
    axis_3d.legend(loc="best")

    axis_xy.set_title("Top view (XY)")
    axis_xy.set_xlabel("X [m]")
    axis_xy.set_ylabel("Y [m]")
    axis_xy.set_aspect("equal", adjustable="datalim")
    axis_xy.grid(True, alpha=0.25)
    axis_xy.legend(loc="best")

    start = intervals[0][0]
    end = intervals[-1][1]
    end_text = "bag end" if end is None else "%.3f s" % end
    fig.suptitle(
        "%s\nactive velocity intervals: %.3f s - %s (%d intervals)"
        % (title, start, end_text, len(intervals))
    )
    fig.savefig(output_path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description="Visualize cloud, odom and command path while velocity is non-zero."
    )
    parser.add_argument("bag", help="输入 rosbag 文件")
    parser.add_argument("-o", "--output", help="输出 PNG 路径")
    parser.add_argument(
        "--velocity-eps", type=float, default=0.0,
        help="速度分量阈值，默认 0，严格按非零判断"
    )
    parser.add_argument(
        "--max-points", type=int, default=500000,
        help="最多绘制的点云点数，默认 500000"
    )
    parser.add_argument(
        "--scan-stride", type=int, default=1,
        help="每帧点云抽样步长，默认 1"
    )
    args = parser.parse_args()
    if args.scan_stride < 1 or args.max_points < 1:
        parser.error("--scan-stride 和 --max-points 必须为正数")
    if not os.path.isfile(args.bag):
        parser.error("bag 文件不存在: %s" % args.bag)

    output = args.output
    if output is None:
        root, _ = os.path.splitext(args.bag)
        output = root + "_visualization.png"

    with rosbag.Bag(args.bag, "r") as bag:
        msg_type = load_pos_cmd_type(bag)
        intervals, command_path = get_active_intervals(
            bag, msg_type, args.velocity_eps
        )
        cloud, odom, cloud_count, odom_count = read_active_data(
            bag, intervals, command_path, args.max_points, args.scan_stride
        )

    plot_result(
        cloud, odom, command_path, intervals, output,
        os.path.basename(args.bag)
    )
    print("输出: %s" % os.path.abspath(output))
    print("非零速度时间段: %d" % len(intervals))
    print("有效 cloud_registered 消息: %d" % cloud_count)
    print("有效 odom 消息: %d" % odom_count)
    print("绘制点云点数: %d" % len(cloud))
    print("规划路径点数: %d" % len(command_path))


if __name__ == "__main__":
    try:
        main()
    except (rosbag.ROSBagException, RuntimeError, ValueError) as error:
        print("错误: %s" % error, file=sys.stderr)
        sys.exit(1)
