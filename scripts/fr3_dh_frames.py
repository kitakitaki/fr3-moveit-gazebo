#!/usr/bin/env python3
"""Publish FR3 DH frames from the live URDF joint axes for RViz.

Frames follow the construction rules in the user's textbook images:
Z_i lies on revolute joint i, X_i is the common normal from joint axis i
to axis i+1, and the origin is the common-normal foot on axis i.  For
parallel axes, choose the origins so d_(i+1) is zero.  Frame 0 uses the
base-link origin, with X_0 parallel to X_1 and Z_0 parallel to Z_1.
"""

import math
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


Vec = Tuple[float, float, float]
Mat = Tuple[Tuple[float, float, float], ...]
Pose = Tuple[Vec, Mat]


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def norm(a: Vec) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vec) -> Vec:
    length = norm(a)
    if length < 1e-10:
        raise ValueError("cannot normalize a zero vector")
    return scale(a, 1.0 / length)


def mat_vec(m: Mat, v: Vec) -> Vec:
    return tuple(sum(m[r][c] * v[c] for c in range(3)) for r in range(3))  # type: ignore[return-value]


def mat_mul(a: Mat, b: Mat) -> Mat:
    return tuple(tuple(sum(a[r][k] * b[k][c] for k in range(3))
                       for c in range(3)) for r in range(3))


IDENTITY: Mat = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def quaternion_matrix(x: float, y: float, z: float, w: float) -> Mat:
    length = math.sqrt(x * x + y * y + z * z + w * w)
    if length < 1e-12:
        return IDENTITY
    x, y, z, w = x / length, y / length, z / length, w / length
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def rotation_from_axes(x_axis: Vec, z_axis: Vec) -> Mat:
    z = unit(z_axis)
    x0 = sub(x_axis, scale(z, dot(x_axis, z)))
    if norm(x0) < 1e-9:
        candidate = (1.0, 0.0, 0.0) if abs(z[0]) < 0.8 else (0.0, 1.0, 0.0)
        x0 = sub(candidate, scale(z, dot(candidate, z)))
    x = unit(x0)
    y = unit(cross(z, x))
    x = unit(cross(y, z))
    return ((x[0], y[0], z[0]),
            (x[1], y[1], z[1]),
            (x[2], y[2], z[2]))


def common_normal(p: Vec, u: Vec, q: Vec, v: Vec,
                  fallback: Optional[Vec] = None,
                  intersecting_twist_sign: float = 1.0) -> Tuple[Vec, Vec, Vec]:
    """Return origin on axis p+tu, origin on q+sv, and directed common normal."""
    u, v = unit(u), unit(v)
    w = sub(p, q)
    uv = dot(u, v)
    denom = 1.0 - uv * uv
    if denom > 1e-10:
        d, e = dot(u, w), dot(v, w)
        t = (uv * e - d) / denom
        s = (e - uv * d) / denom
        origin_i = add(p, scale(u, t))
        origin_next = add(q, scale(v, s))
        displacement = sub(origin_next, origin_i)
        if norm(displacement) > 1e-8:
            return origin_i, origin_next, unit(displacement)
        # For intersecting axes the common normal has no from-to direction.
        # Choose its sign to retain the alpha_i sign used in the DH table.
        normal = scale(cross(u, v), intersecting_twist_sign)
        if fallback is not None and dot(normal, fallback) < 0.0:
            normal = scale(normal, -1.0)
        return origin_i, origin_next, unit(normal)

    # Parallel axes: the normal's axial location is not unique.  Choose a
    # convenient point here; the DH origin is aligned with O_(i+1) below so
    # the corresponding d_(i+1) is exactly zero.
    origin_i = p
    displacement = sub(q, p)
    displacement = sub(displacement, scale(u, dot(displacement, u)))
    if norm(displacement) > 1e-8:
        return origin_i, add(origin_i, displacement), unit(displacement)

    # Coincident axes have no unique common normal; continue a stable prior X.
    candidate = fallback if fallback is not None else (1.0, 0.0, 0.0)
    candidate = sub(candidate, scale(u, dot(candidate, u)))
    if norm(candidate) < 1e-8:
        candidate = cross(u, (0.0, 1.0, 0.0))
    return origin_i, origin_next, unit(candidate)


class FR3DHFrames(Node):
    def __init__(self) -> None:
        super().__init__("fr3_dh_frames")
        self.declare_parameter("base_frame", "fr3_link0")
        self.declare_parameter("link_prefix", "fr3_link")
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.link_prefix = str(self.get_parameter("link_prefix").value)
        self.transforms: Dict[str, TransformStamped] = {}
        self.marker_pub = self.create_publisher(MarkerArray, "/fr3_dh_visualization", 10)
        self.create_subscription(TFMessage, "/tf", self.tf_callback, 100)
        self.create_subscription(TFMessage, "/tf_static", self.tf_callback, 100)
        self.create_timer(0.05, self.publish_dh_frames)
        self.get_logger().info(
            "Waiting for live FR3 link transforms; textbook DH axes 0..8 will publish on /fr3_dh_visualization")

    def tf_callback(self, message: TFMessage) -> None:
        for transform in message.transforms:
            self.transforms[transform.child_frame_id.lstrip("/")] = transform

    def robot_link_poses(self) -> Optional[List[Pose]]:
        # Link i's local Z axis is the axis of revolute joint i in this URDF.
        poses: List[Pose] = [( (0.0, 0.0, 0.0), IDENTITY )]
        for i in range(1, 8):
            child = f"{self.link_prefix}{i}"
            transform = self.transforms.get(child)
            if transform is None or transform.header.frame_id.lstrip("/") != f"{self.link_prefix}{i - 1}":
                return None
            tr = transform.transform.translation
            rot = transform.transform.rotation
            local_p: Vec = (tr.x, tr.y, tr.z)
            local_r = quaternion_matrix(rot.x, rot.y, rot.z, rot.w)
            parent_p, parent_r = poses[-1]
            poses.append((add(parent_p, mat_vec(parent_r, local_p)),
                          mat_mul(parent_r, local_r)))
        return poses

    def publish_dh_frames(self) -> None:
        poses = self.robot_link_poses()
        if poses is None:
            return

        origins: List[Vec] = [(0.0, 0.0, 0.0)]
        rotations: List[Mat] = [IDENTITY]
        axes = [mat_vec(rotation, (0.0, 0.0, 1.0)) for _, rotation in poses[1:]]
        points = [position for position, _ in poses[1:]]
        x_axes: List[Vec] = []

        previous_x: Optional[Vec] = None
        # alpha_1...alpha_6 from the parameter table on the DH slide; this
        # resolves the sign ambiguity when neighboring axes intersect.
        twist_signs = (-1.0, 1.0, 1.0, -1.0, 1.0, 1.0)
        for index in range(6):
            origin_i, _, x_axis = common_normal(
                points[index], axes[index], points[index + 1], axes[index + 1],
                previous_x, twist_signs[index])
            x_axes.append(x_axis)
            origins.append(origin_i)
            rotations.append(rotation_from_axes(x_axis, axes[index]))
            previous_x = x_axis

        # Terminal frame: origin on joint-7 axis; X_7 is parallel to X_6.
        origins.append(points[6])
        x7 = x_axes[-1]
        rotations.append(rotation_from_axes(x7, axes[6]))

        # For parallel neighboring joint axes, their common-normal foot can
        # slide along Z_i.  Use that freedom to align O_i with O_(i+1), making
        # the corresponding DH offset d_(i+1) zero as in the reference rule.
        for i in range(6, 0, -1):
            z_i = unit(axes[i - 1])
            if norm(cross(z_i, unit(axes[i]))) < 1e-8:
                delta = sub(origins[i + 1], origins[i])
                origins[i] = add(origins[i], scale(z_i, dot(delta, z_i)))

        # Boundary frame {0}: base-link origin, X_0 || X_1 and Z_0 || Z_1.
        rotations[0] = rotations[1]

        # Tool frame {8}: fixed 0.107 m along the terminal Z axis, with the
        # same orientation as {7}, matching the FR3 joint8 fixed transform.
        z7 = mat_vec(rotations[7], (0.0, 0.0, 1.0))
        origins.append(add(origins[7], scale(z7, 0.107)))
        rotations.append(rotations[7])

        self.publish_markers(origins, rotations)

    def publish_markers(self, origins: List[Vec], rotations: List[Mat]) -> None:
        now = self.get_clock().now().to_msg()
        marker_array = MarkerArray()
        axes = (("x", (1.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
                ("y", (0.0, 1.0, 0.0), (0.0, 1.0, 0.0)),
                ("z", (0.0, 0.0, 1.0), (0.0, 0.0, 1.0)))
        axis_length = 0.18

        for frame_index, (origin, rotation) in enumerate(zip(origins, rotations)):
            for axis_index, (axis_name, local_axis, color) in enumerate(axes):
                direction = unit(mat_vec(rotation, local_axis))
                length = 0.26 if frame_index == 5 and axis_name == "y" else axis_length
                tip = add(origin, scale(direction, length))

                arrow = Marker()
                arrow.header.frame_id = self.base_frame
                arrow.header.stamp = now
                arrow.ns = "fr3_dh_axes"
                arrow.id = frame_index * 3 + axis_index
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.orientation.w = 1.0
                arrow.points = [Point(x=origin[0], y=origin[1], z=origin[2]),
                                Point(x=tip[0], y=tip[1], z=tip[2])]
                arrow.scale.x = 0.0035
                arrow.scale.y = 0.009
                arrow.scale.z = 0.014
                arrow.color.r, arrow.color.g, arrow.color.b = color
                arrow.color.a = 1.0
                marker_array.markers.append(arrow)

                label_position = add(origin, scale(direction, length + 0.014))
                label = Marker()
                label.header.frame_id = self.base_frame
                label.header.stamp = now
                label.ns = "fr3_dh_axis_labels"
                label.id = 100 + frame_index * 3 + axis_index
                label.type = Marker.TEXT_VIEW_FACING
                label.action = Marker.ADD
                label.pose.position.x = label_position[0]
                label.pose.position.y = label_position[1]
                label.pose.position.z = label_position[2]
                label.pose.orientation.w = 1.0
                label.scale.z = 0.020
                label.color.r, label.color.g, label.color.b = color
                label.color.a = 1.0
                label.text = f"{axis_name}{frame_index}"
                marker_array.markers.append(label)

        self.marker_pub.publish(marker_array)


def main() -> None:
    rclpy.init()
    node = FR3DHFrames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
