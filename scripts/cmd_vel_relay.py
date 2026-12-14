#!/usr/bin/env python3
"""Carry velocity commands safely across a lossy link (e.g. Nav2 on the
Jetson commanding the Spot driver on the robot laptop over Wi-Fi).

A Twist has no timestamp, so a command that sat in a Wi-Fi/zenoh queue
for a second is indistinguishable from a fresh one. This relay adds the
timestamp on the sending side and enforces freshness on the robot side.

  stamp mode (next to Nav2):
      Twist <in_topic, default /cmd_vel_nav2>
        -> TwistStamped <out_topic, default /cmd_vel_stamped> (stamp = now)

  guard mode (next to the Spot driver):
      TwistStamped <in_topic, default /cmd_vel_stamped>
        -> Twist <out_topic, default /cmd_vel>
      * drops commands older than max_age (default 0.3 s) or older than the
        last forwarded one (out of order). Clocks on both machines must be
        synchronised (chrony);
      * clamps linear x/y to max_linear and angular z to max_angular;
      * publishes one zero Twist when no fresh command arrived for max_age
        after a non-zero one (the Spot driver already stops after
        cmd_duration, this just makes the stop explicit).

Usage:
  cmd_vel_relay.py stamp [--ros-args -p in_topic:=... -p out_topic:=...]
  cmd_vel_relay.py guard [--ros-args -p max_age:=0.3 -p max_linear:=0.5 ...]
"""
import sys

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time

# Depth 1: under a backlog only the newest command matters.
LATEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.RELIABLE)


def clamp(v, lim):
    return max(-lim, min(lim, v))


class Stamp(Node):
    def __init__(self):
        super().__init__("cmd_vel_stamper")
        in_topic = self.declare_parameter("in_topic", "/cmd_vel_nav2").value
        out_topic = self.declare_parameter("out_topic", "/cmd_vel_stamped").value
        self.pub = self.create_publisher(TwistStamped, out_topic, LATEST)
        self.create_subscription(Twist, in_topic, self.cb, LATEST)
        self.get_logger().info(f"stamping {in_topic} -> {out_topic}")

    def cb(self, msg):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "body"
        out.twist = msg
        self.pub.publish(out)


class Guard(Node):
    def __init__(self):
        super().__init__("cmd_vel_guard")
        in_topic = self.declare_parameter("in_topic", "/cmd_vel_stamped").value
        out_topic = self.declare_parameter("out_topic", "/cmd_vel").value
        self.max_age = self.declare_parameter("max_age", 0.3).value
        self.max_lin = self.declare_parameter("max_linear", 0.5).value
        self.max_ang = self.declare_parameter("max_angular", 0.8).value
        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(TwistStamped, in_topic, self.cb, LATEST)
        self.last_stamp = None
        self.last_fwd = None
        self.moving = False
        self.dropped = 0
        self.forwarded = 0
        self.create_timer(0.05, self.watchdog)
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f"guarding {in_topic} -> {out_topic}: max_age={self.max_age}s "
            f"max_linear={self.max_lin} max_angular={self.max_ang}")

    def cb(self, msg):
        now = self.get_clock().now()
        stamp = Time.from_msg(msg.header.stamp)
        age = (now - stamp).nanoseconds * 1e-9
        stale = age > self.max_age or age < -self.max_age
        out_of_order = self.last_stamp is not None and stamp < self.last_stamp
        if stale or out_of_order:
            self.dropped += 1
            self.get_logger().warn(
                f"dropped command: age={age:+.3f}s"
                + (" (out of order)" if out_of_order else "")
                + (" -- clocks not synchronised?" if age < -self.max_age else ""),
                throttle_duration_sec=1.0)
            return
        self.last_stamp = stamp
        t = Twist()
        t.linear.x = clamp(msg.twist.linear.x, self.max_lin)
        t.linear.y = clamp(msg.twist.linear.y, self.max_lin)
        t.angular.z = clamp(msg.twist.angular.z, self.max_ang)
        self.pub.publish(t)
        self.forwarded += 1
        self.last_fwd = now
        self.moving = any((t.linear.x, t.linear.y, t.angular.z))

    def watchdog(self):
        if not self.moving or self.last_fwd is None:
            return
        if (self.get_clock().now() - self.last_fwd).nanoseconds * 1e-9 > self.max_age:
            self.pub.publish(Twist())
            self.moving = False
            self.get_logger().warn("command stream stalled: sent zero velocity")

    def report(self):
        if self.forwarded or self.dropped:
            self.get_logger().info(
                f"last 5 s: forwarded {self.forwarded}, dropped {self.dropped}")
        self.forwarded = self.dropped = 0


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)
    if len(args) < 2 or args[1] not in ("stamp", "guard"):
        print(__doc__)
        sys.exit(2)
    rclpy.init()
    node = Stamp() if args[1] == "stamp" else Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if isinstance(node, Guard) and rclpy.ok():
            node.pub.publish(Twist())


if __name__ == "__main__":
    main()
