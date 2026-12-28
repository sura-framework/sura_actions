#!/usr/bin/env python3
# Copyright 2026 Universitat Jaume I - IRSLab / CIRTESU
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Publish the net inspection XML path and its waypoints for RViz."""

import argparse
import math
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray


def read_path(path_file):
    root = ET.parse(path_file).getroot()
    if root.tag != "path":
        raise ValueError("Expected a <path> root element")
    frame_id = root.get("frame_id")
    if not frame_id:
        raise ValueError("The path needs a frame_id")
    waypoints = []
    for index, element in enumerate(root.findall("waypoint")):
        if int(element.attrib["index"]) != index:
            raise ValueError("Waypoint indices must start at 0 and be contiguous")
        waypoint = tuple(float(element.attrib[key]) for key in ("x", "y", "z", "yaw"))
        if not all(math.isfinite(value) for value in waypoint):
            raise ValueError(f"Waypoint {index} contains a non-finite value")
        waypoints.append(waypoint)
    if not waypoints:
        raise ValueError("The path contains no waypoints")
    return frame_id, waypoints


class NetInspectionPublisher(Node):
    def __init__(self, frame_id, waypoints, namespace):
        super().__init__("netinspection_path_publisher")
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE
        prefix = f"/{namespace.strip('/')}/netinspection_path"
        self.path_pub = self.create_publisher(Path, f"{prefix}/path", qos)
        self.markers_pub = self.create_publisher(MarkerArray, f"{prefix}/setpoints", qos)
        self.frame_id = frame_id
        self.waypoints = waypoints
        self.timer = self.create_timer(1.0, self.publish_preview)
        self.publish_preview()
        self.get_logger().info(
            f"Publishing {len(waypoints)} setpoints in {frame_id} on "
            f"{prefix}/path and {prefix}/setpoints"
        )

    def publish_preview(self):
        stamp = self.get_clock().now().to_msg()
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = stamp
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        line = Marker()
        line.header = path.header
        line.ns = "netinspection_line"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.04
        line.color.r = 0.0
        line.color.g = 0.7
        line.color.b = 1.0
        line.color.a = 1.0

        for index, (x, y, z, yaw) in enumerate(self.waypoints):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = z
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            path.poses.append(pose)

            point = Point(x=x, y=y, z=z)
            line.points.append(point)

            sphere = Marker()
            sphere.header = path.header
            sphere.ns = "netinspection_setpoints"
            sphere.id = index
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose = pose.pose
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.16
            sphere.color.r = 0.2
            sphere.color.g = 0.8
            sphere.color.b = 1.0
            sphere.color.a = 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header = path.header
            label.ns = "netinspection_indices"
            label.id = index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = z + 0.25
            label.pose.orientation.w = 1.0
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = str(index)
            markers.markers.append(label)

            arrow = Marker()
            arrow.header = path.header
            arrow.ns = "netinspection_yaw"
            arrow.id = index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose = pose.pose
            arrow.scale.x = 0.4
            arrow.scale.y = arrow.scale.z = 0.07
            arrow.color.r = 1.0
            arrow.color.g = 0.75
            arrow.color.a = 1.0
            markers.markers.append(arrow)

        markers.markers.insert(0, line)
        self.path_pub.publish(path)
        self.markers_pub.publish(markers)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--path-file",
        default=(
            get_package_share_directory("sura_actions")
            + "/config/paths/netinspection_path.xml"
        ),
    )
    parser.add_argument("--robot-namespace", default="cirtesub")
    args, ros_args = parser.parse_known_args()
    frame_id, waypoints = read_path(args.path_file)
    rclpy.init(args=ros_args)
    node = NetInspectionPublisher(frame_id, waypoints, args.robot_namespace)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
