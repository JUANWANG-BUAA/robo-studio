#!/usr/bin/env python3
"""
Real ROS 2 Jazzy Mobile Manipulator Development Node
----------------------------------------------------
Demonstrates developing & debugging a real ROS 2 Jazzy robot stack using RoboStudio:
1. Publishes real ROS 2 Jazzy topics over DDS:
   - /lidar/points     (sensor_msgs/msg/PointCloud2, 3D corridor + obstacles)
   - /scan             (sensor_msgs/msg/LaserScan, 360-beam 2D LiDAR)
   - /odom             (nav_msgs/msg/Odometry, closed-loop PID waypoint tracker)
   - /tf               (tf2_msgs/msg/TFMessage, map -> base_link -> lidar_link)
   - /joint_states     (sensor_msgs/msg/JointState, 6-DoF SO-101 driven by live RoboStudio IK!)
   - /robot/cmd_vel    (geometry_msgs/msg/TwistStamped, custom/non-fast-path CDR check)
2. Streams live PID tracking errors, IK error, and VLA policy state via RoboStudio Python SDK.
"""

import math
import struct
import sys
import time
import urllib.request
import json

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan, PointCloud2, PointField
from tf2_msgs.msg import TFMessage

sys.path.insert(0, "../")
from robostudio import RoboStudioClient


WAYPOINTS = [
    (4.0, 0.0),
    (5.5, 3.5),
    (1.5, 5.0),
    (-2.5, 3.0),
    (-1.5, -1.5),
    (2.5, -2.0),
]


class JazzyRobotDevNode(Node):
    def __init__(self, studio_url: str, use_sdk: bool = True) -> None:
        super().__init__("robostudio_jazzy_dev_robot")
        self.studio_url = studio_url
        self.use_sdk = use_sdk
        self.studio = RoboStudioClient(studio_url, timeout=0.5) if use_sdk else None

        self.pub_pc = self.create_publisher(PointCloud2, "/lidar/points", 10)
        self.pub_scan = self.create_publisher(LaserScan, "/scan", 10)
        self.pub_odom = self.create_publisher(Odometry, "/odom", 10)
        self.pub_tf = self.create_publisher(TFMessage, "/tf", 10)
        self.pub_joints = self.create_publisher(JointState, "/joint_states", 10)
        self.pub_cmd = self.create_publisher(TwistStamped, "/robot/cmd_vel", 10)

        # Differential-drive robot state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.wp_idx = 0
        self.step = 0
        self.t0 = time.monotonic()
        self.joints = [0.0, -0.2, 0.6, -0.3, 0.0, 0.4]
        self.last_ik_err_mm = 0.0

        # PID gains (live tunable during development!)
        self.kp_lin = 0.85
        self.kp_ang = 2.1

        self.timer = self.create_timer(0.1, self.on_tick)  # 10 Hz
        self.get_logger().info(f"JazzyRobotDevNode started (studio={studio_url}, sdk={use_sdk})")

    def _now_msg(self) -> RosTime:
        now = self.get_clock().now().to_msg()
        return now

    def _call_studio_ik(self, target_xyz):
        try:
            body = json.dumps({"target": target_xyz, "seed_joints": self.joints}).encode()
            req = urllib.request.Request(
                f"{self.studio_url}/api/robot/ik",
                data=body,
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=0.3) as resp:
                data = json.loads(resp.read().decode())
                if data.get("ok") and len(data.get("joints", [])) == 6:
                    self.joints = [float(v) for v in data["joints"]]
                    self.last_ik_err_mm = float(data.get("pos_error_mm", 0.0))
        except Exception:
            pass

    def on_tick(self) -> None:
        dt = 0.1
        t = time.monotonic() - self.t0
        self.step += 1

        # 1. Closed-loop PID waypoint tracker
        gx, gy = WAYPOINTS[self.wp_idx]
        dx = gx - self.x
        dy = gy - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.45:
            self.wp_idx = (self.wp_idx + 1) % len(WAYPOINTS)
            gx, gy = WAYPOINTS[self.wp_idx]
            dx = gx - self.x
            dy = gy - self.y
            dist = math.hypot(dx, dy)

        desired_yaw = math.atan2(dy, dx)
        heading_err = math.atan2(math.sin(desired_yaw - self.yaw), math.cos(desired_yaw - self.yaw))
        v_cmd = max(0.0, min(1.2, self.kp_lin * dist * max(0.2, math.cos(heading_err))))
        w_cmd = max(-1.5, min(1.5, self.kp_ang * heading_err))

        self.x += v_cmd * math.cos(self.yaw) * dt
        self.y += v_cmd * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + w_cmd * dt), math.cos(self.yaw + w_cmd * dt))

        stamp = self._now_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        # 2. Publish /odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_cmd
        odom.twist.twist.angular.z = w_cmd
        self.pub_odom.publish(odom)

        # 3. Publish /tf (map -> base_link -> lidar_link)
        tf_base = TransformStamped()
        tf_base.header.stamp = stamp
        tf_base.header.frame_id = "map"
        tf_base.child_frame_id = "base_link"
        tf_base.transform.translation.x = self.x
        tf_base.transform.translation.y = self.y
        tf_base.transform.rotation.z = qz
        tf_base.transform.rotation.w = qw

        tf_lidar = TransformStamped()
        tf_lidar.header.stamp = stamp
        tf_lidar.header.frame_id = "base_link"
        tf_lidar.child_frame_id = "lidar_link"
        tf_lidar.transform.translation.x = 0.15
        tf_lidar.transform.translation.z = 0.42
        tf_lidar.transform.rotation.w = 1.0

        self.pub_tf.publish(TFMessage(transforms=[tf_base, tf_lidar]))

        # 4. Publish /robot/cmd_vel (TwistStamped - tests dynamic CDR!)
        cmd = TwistStamped()
        cmd.header.stamp = stamp
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = v_cmd
        cmd.twist.angular.z = w_cmd
        self.pub_cmd.publish(cmd)

        # 5. Publish /scan (360-beam LaserScan of structured room + pillars)
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "lidar_link"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / 180.0
        scan.range_min = 0.15
        scan.range_max = 18.0
        ranges = []
        intensities = []
        pts_buf = bytearray()
        num_pts = 0
        for i in range(180):
            a = scan.angle_min + i * scan.angle_increment
            # Structured lab corridor + 4 pillars
            r = 6.5 + 1.8 * math.cos(2.0 * (a + self.yaw)) + 0.6 * math.sin(4.0 * a)
            r = max(0.8, min(14.0, r))
            ranges.append(float(r))
            intensities.append(0.8)
            for layer_z in (0.15, 0.55, 1.15, 1.85):
                px = r * math.cos(a)
                py = r * math.sin(a)
                pz = layer_z + 0.08 * math.sin(a * 3.0)
                inten = 0.4 + 0.5 * (layer_z / 2.0)
                pts_buf.extend(struct.pack("<ffff", px, py, pz, inten))
                num_pts += 1
        scan.ranges = ranges
        scan.intensities = intensities
        self.pub_scan.publish(scan)

        # 6. Publish /lidar/points (PointCloud2, 720 3D points/frame)
        pc = PointCloud2()
        pc.header.stamp = stamp
        pc.header.frame_id = "lidar_link"
        pc.height = 1
        pc.width = num_pts
        pc.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        pc.is_bigendian = False
        pc.point_step = 16
        pc.row_step = 16 * num_pts
        pc.is_dense = True
        pc.data = bytes(pts_buf)
        self.pub_pc.publish(pc)

        # 7. Closed-loop 6-DoF IK from RoboStudio every 5 ticks + publish /joint_states
        ee_x = 0.30 + 0.07 * math.cos(t * 0.9)
        ee_y = 0.14 * math.sin(t * 0.9)
        ee_z = 0.54 + 0.06 * math.sin(t * 1.3)
        if self.use_sdk and self.step % 5 == 0:
            self._call_studio_ik([ee_x, ee_y, ee_z])

        js = JointState()
        js.header.stamp = stamp
        js.name = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
        js.position = list(self.joints)
        js.velocity = [0.05] * 6
        js.effort = [1.4, 2.8, 2.1, 1.1, 0.5, 0.7]
        self.pub_joints.publish(js)

        # 8. Stream live PID & IK dev metrics via RoboStudio Python SDK
        if self.studio is not None and self.step % 2 == 0:
            try:
                self.studio.log_scalars({
                    "jazzy/pos_err_m": dist,
                    "jazzy/heading_err_deg": math.degrees(heading_err),
                    "jazzy/v_cmd_mps": v_cmd,
                    "jazzy/w_cmd_rps": w_cmd,
                    "jazzy/ik_err_mm": self.last_ik_err_mm,
                })
            except Exception:
                pass


def main() -> None:
    rclpy.init()
    studio_url = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:9000"
    use_sdk = "--no-sdk" not in sys.argv
    node = JazzyRobotDevNode(studio_url, use_sdk=use_sdk)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
