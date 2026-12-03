#!/usr/bin/env python3
"""AprilTag labels + log for Foxglove (started by ~/mapping.sh).

Listens to apriltag_node's detections (/apriltag/detections), finds each tag in the map with TF
(apriltag_node publishes camera -> tag36h11:<id>), and:
  - publishes /apriltag/markers (MarkerArray): a square the size of the tag plus a "Tag <id>" label,
    for Foxglove's 3D panel. Markers are kept in the odom frame, so they follow the map when
    RTAB-Map corrects it (map -> odom).
  - logs to /rosout (Foxglove Log panel): when a tag is first seen, when its position moves by
    more than MOVE_LOG_M, and a periodic summary of every tag seen so far.

RTAB-Map itself also gets the detections (it subscribes to /apriltag/detections) and adds each tag
to the map graph as a landmark, which is what rtabmap_viz draws and labels.

Usage: python3 apriltag_labels.py [tag_size_m]
"""
import math
import sys

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from apriltag_msgs.msg import AprilTagDetectionArray
from visualization_msgs.msg import Marker, MarkerArray

MAP_FRAME = "map"
FIXED_FRAME = "odom"   # markers live here so loop-closure corrections move them with the map
TF_GRACE = 1.0         # seconds a tag's TF may lag its first detection before warning
MOVE_LOG_M = 0.20      # log again if a tag's estimate moves more than this
SMOOTHING = 0.2        # weight of each new sighting in the running position average
MIN_MARGIN = 20.0      # ignore weak detections (decision_margin below this)


class TagLabels(Node):
    def __init__(self, tag_size):
        super().__init__("apriltag_labels")
        self.tag_size = tag_size
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_missing = {}  # tag frame -> time its TF was first found missing
        self.tags = {}  # id -> dict(t=[x,y,z] in odom, q=(x,y,z,w), logged=[x,y,z], n=sightings)
        self.create_subscription(AprilTagDetectionArray, "/apriltag/detections", self.on_detections, 10)
        self.pub = self.create_publisher(MarkerArray, "/apriltag/markers", 10)
        self.create_timer(0.5, self.publish_markers)
        self.create_timer(30.0, self.log_summary)
        self.get_logger().info(f"AprilTag labels running (tag size {tag_size} m)")

    def lookup(self, target, source, stamp):
        """Transform at the image time; fall back to the latest one if that's not buffered."""
        try:
            return self.tf_buffer.lookup_transform(target, source, stamp, Duration(seconds=0.1))
        except TransformException:
            return self.tf_buffer.lookup_transform(target, source, Time())

    def map_xyz(self, odom_xyz):
        """Position in the map frame (for logs), using the current map -> odom correction."""
        try:
            tf = self.tf_buffer.lookup_transform(MAP_FRAME, FIXED_FRAME, Time())
        except TransformException:
            return odom_xyz
        t, q = tf.transform.translation, tf.transform.rotation
        return [a + b for a, b in zip(rotate(q, odom_xyz), (t.x, t.y, t.z))]

    def on_detections(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        for det in msg.detections:
            if det.decision_margin < MIN_MARGIN:
                continue
            frame = f"{det.family}:{det.id}"
            try:
                tf = self.lookup(FIXED_FRAME, frame, stamp)
            except TransformException as e:
                # A tag's first detection can arrive just before apriltag_node's TF for it does:
                # only warn if the TF is still missing a second later.
                now = self.get_clock().now().nanoseconds / 1e9
                if now - self.tf_missing.setdefault(frame, now) > TF_GRACE:
                    self.get_logger().warn(f"No TF for {frame}: {e}", throttle_duration_sec=5.0)
                continue
            self.tf_missing.pop(frame, None)
            p, r = tf.transform.translation, tf.transform.rotation
            xyz, q = [p.x, p.y, p.z], (r.x, r.y, r.z, r.w)
            tag = self.tags.get(det.id)
            if tag is None:
                self.tags[det.id] = {"t": xyz, "q": q, "logged": xyz, "n": 1}
                x, y, z = self.map_xyz(xyz)
                self.get_logger().info(
                    f"NEW Tag {det.id} detected at map x={x:.2f} y={y:.2f} z={z:.2f} m "
                    f"(margin {det.decision_margin:.0f})")
                continue
            tag["t"] = [(1 - SMOOTHING) * a + SMOOTHING * b for a, b in zip(tag["t"], xyz)]
            tag["q"] = q
            tag["n"] += 1
            if math.dist(tag["t"], tag["logged"]) > MOVE_LOG_M:
                tag["logged"] = list(tag["t"])
                x, y, z = self.map_xyz(tag["t"])
                self.get_logger().info(f"Tag {det.id} estimate moved to map x={x:.2f} y={y:.2f} z={z:.2f} m")

    def publish_markers(self):
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for tag_id, tag in self.tags.items():
            square = Marker()
            square.header.frame_id, square.header.stamp = FIXED_FRAME, now
            square.ns, square.id, square.type = "apriltag", tag_id, Marker.CUBE
            square.pose.position.x, square.pose.position.y, square.pose.position.z = tag["t"]
            (square.pose.orientation.x, square.pose.orientation.y,
             square.pose.orientation.z, square.pose.orientation.w) = tag["q"]
            # Tag frame: x/y in the tag plane, z out of it
            square.scale.x = square.scale.y = self.tag_size
            square.scale.z = 0.01
            square.color.r, square.color.g, square.color.b, square.color.a = 1.0, 0.6, 0.0, 0.9

            label = Marker()
            label.header.frame_id, label.header.stamp = FIXED_FRAME, now
            label.ns, label.id, label.type = "apriltag_label", tag_id, Marker.TEXT_VIEW_FACING
            label.pose.position.x, label.pose.position.y = tag["t"][0], tag["t"][1]
            label.pose.position.z = tag["t"][2] + self.tag_size / 2 + 0.15
            label.pose.orientation.w = 1.0
            label.scale.z = 0.2
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f"Tag {tag_id}"
            arr.markers += [square, label]
        if arr.markers:
            self.pub.publish(arr)

    def log_summary(self):
        if not self.tags:
            self.get_logger().info("No AprilTags seen yet")
            return
        parts = []
        for tag_id in sorted(self.tags):
            x, y, _ = self.map_xyz(self.tags[tag_id]["t"])
            parts.append(f"{tag_id}: ({x:.2f}, {y:.2f}) x{self.tags[tag_id]['n']}")
        self.get_logger().info("Tags in map: " + "; ".join(parts))


def rotate(q, v):
    """Rotate vector v by quaternion q = (x, y, z, w)."""
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    vx, vy, vz = v
    tx = 2 * (qy * vz - qz * vy)
    ty = 2 * (qz * vx - qx * vz)
    tz = 2 * (qx * vy - qy * vx)
    return [vx + qw * tx + qy * tz - qz * ty,
            vy + qw * ty + qz * tx - qx * tz,
            vz + qw * tz + qx * ty - qy * tx]


def main():
    rclpy.init()
    node = TagLabels(float(sys.argv[1]) if len(sys.argv) > 1 else 0.15)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
