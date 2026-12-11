#!/usr/bin/env python3
"""Publish full odometry and active position-command paths for RViz replay."""

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from quadrotor_msgs.msg import PositionCommand


class ReplayPaths:
    def __init__(self):
        self.velocity_eps = rospy.get_param("~velocity_eps", 0.0)
        self.active = False
        self.frame_id = "world"
        self.command_path = Path()
        self.odom_path = Path()
        self.command_pub = rospy.Publisher(
            "/planning/velocity_nonzero_path", Path, queue_size=1, latch=True
        )
        self.odom_pub = rospy.Publisher(
            "/planning/velocity_nonzero_odom_path", Path, queue_size=1, latch=True
        )
        rospy.Subscriber(
            "/planning/pos_cmd", PositionCommand, self.command_callback, queue_size=1000
        )
        rospy.Subscriber(
            "/ekf_fuser/odom", Odometry, self.odom_callback, queue_size=1000
        )

    def _prepare_path(self, path, stamp, frame_id):
        path.header.stamp = stamp
        path.header.frame_id = frame_id or self.frame_id

    def command_callback(self, message):
        velocity = message.velocity
        self.active = (
            max(abs(velocity.x), abs(velocity.y), abs(velocity.z))
            > self.velocity_eps
        )
        if not self.active:
            return
        self.frame_id = message.header.frame_id or self.frame_id
        pose = PoseStamped()
        pose.header = message.header
        pose.header.frame_id = self.frame_id
        pose.pose.position = message.position
        pose.pose.orientation.w = 1.0
        self.command_path.poses.append(pose)
        self._prepare_path(self.command_path, message.header.stamp, self.frame_id)
        self.command_pub.publish(self.command_path)

    def odom_callback(self, message):
        if not self.active:
            return
        self.frame_id = message.header.frame_id or self.frame_id
        pose = PoseStamped()
        pose.header = message.header
        pose.header.frame_id = self.frame_id
        pose.pose = message.pose.pose
        self.odom_path.poses.append(pose)
        self._prepare_path(self.odom_path, message.header.stamp, self.frame_id)
        self.odom_pub.publish(self.odom_path)


def main():
    rospy.init_node("velocity_nonzero_rviz_path")
    ReplayPaths()
    rospy.spin()


if __name__ == "__main__":
    main()
