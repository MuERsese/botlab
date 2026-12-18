"""Shared helpers for the competition mission nodes.

A MissionNode runs its `run()` method in a background thread while the ROS executor
spins in the main thread, so mission code can be written as plain sequential Python
(goto -> spin -> goto ...) and simply wait on state updated by the callbacks.

Interfaces used (all provided by mbot_nav / mbot_slam / mbot_vision):
    /goal_pose            (PoseStamped)   -> navigation_node
    /nav_cancel           (Empty)         -> navigation_node
    /nav_status           (String)        <- navigation_node: ACTIVE/SUCCEEDED/FAILED/CANCELED
    /controller_idle      (Bool)          <- controller_node
    /cmd_vel              (Twist)         -> firmware (only while the controller is idle)
    /detections           (AprilTagDetectionArray) <- apriltag_node
    TF map->base_footprint, odom->base_footprint, base_footprint->tag_<id>
"""
import math
import threading
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_msgs.msg import Bool, Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from apriltag_msgs.msg import AprilTagDetectionArray
except ImportError:  # allows importing the module on machines without apriltag_msgs
    AprilTagDetectionArray = None


def wrap_to_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    from geometry_msgs.msg import Quaternion
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def rotate_vector(q, v):
    """Rotate vector v=(x,y,z) by quaternion q (geometry_msgs Quaternion)."""
    x, y, z = v
    qx, qy, qz, qw = q.x, q.y, q.z, q.w
    # t = 2 * cross(q.xyz, v)
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    # v' = v + w * t + cross(q.xyz, t)
    return (x + qw * tx + (qy * tz - qz * ty),
            y + qw * ty + (qz * tx - qx * tz),
            z + qw * tz + (qx * ty - qy * tx))


class MissionAborted(Exception):
    pass


class MissionNode(Node):
    """Base class with navigation / motion / AprilTag helpers."""

    def __init__(self, name):
        super().__init__(name)
        self.declare_parameter('tag_frame_prefix', 'tag_')
        self.declare_parameter('nav_timeout', 90.0)
        self.tag_prefix = self.get_parameter('tag_frame_prefix').value
        self.nav_timeout = float(self.get_parameter('nav_timeout').value)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.cancel_pub = self.create_publisher(Empty, '/nav_cancel', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.initpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.global_loc_pub = self.create_publisher(Empty, '/global_localization', 10)

        self._lock = threading.Lock()
        self.nav_status = ''
        self.nav_status_seq = 0
        self.controller_idle = True
        self.localization_converged = False
        self.detections = {}  # id -> (stamp Time, wall time)

        self.create_subscription(String, '/nav_status', self._on_nav_status, latched)
        self.create_subscription(Bool, '/controller_idle', self._on_idle, 10)
        self.create_subscription(Bool, '/localization_converged', self._on_converged,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if AprilTagDetectionArray is not None:
            self.create_subscription(AprilTagDetectionArray, '/detections', self._on_detections, 10)

    # ------------------------------------------------------------------ callbacks
    def _on_nav_status(self, msg):
        with self._lock:
            self.nav_status = msg.data
            self.nav_status_seq += 1

    def _on_idle(self, msg):
        self.controller_idle = msg.data

    def _on_converged(self, msg):
        self.localization_converged = msg.data

    def _on_detections(self, msg):
        now = time.monotonic()
        stamp = Time.from_msg(msg.header.stamp)
        for det in msg.detections:
            self.detections[int(det.id)] = (stamp, now)

    # ------------------------------------------------------------------ TF helpers
    def lookup_pose(self, parent='map', child='base_footprint', stamp=None, timeout=0.2):
        """Return (x, y, yaw) of child in parent, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(parent, child, stamp or Time(),
                                                 timeout=Duration(seconds=timeout))
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_from_quat(tf.transform.rotation))

    def robot_pose(self, frame='map'):
        return self.lookup_pose(frame, 'base_footprint')

    def tag_frame(self, tag_id):
        return f'{self.tag_prefix}{tag_id}'

    def fresh_tag(self, tag_id, max_age=0.5):
        """Detection stamp of tag_id if it was seen within max_age seconds, else None."""
        det = self.detections.get(int(tag_id))
        if det is None:
            return None
        stamp, wall = det
        if time.monotonic() - wall > max_age:
            return None
        return stamp

    def tag_in_frame(self, tag_id, frame, max_age=0.5):
        """Tag pose relative to `frame` at the time of its latest fresh detection.

        Returns (x, y, z, normal_yaw) where normal_yaw is the heading (in `frame`) of the
        direction from the tag towards the viewer (the outward face normal), or None.
        """
        stamp = self.fresh_tag(tag_id, max_age)
        if stamp is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(frame, self.tag_frame(tag_id), stamp,
                                                 timeout=Duration(seconds=0.2))
        except TransformException:
            return None
        t = tf.transform.translation
        # The tag's z axis is its face normal. Depending on the pose estimation method it
        # points into or out of the tag, so pick the sign that faces the camera.
        nx, ny, _ = rotate_vector(tf.transform.rotation, (0.0, 0.0, 1.0))
        cam = self.lookup_pose(frame, 'camera', stamp)
        if cam is not None:
            if nx * (cam[0] - t.x) + ny * (cam[1] - t.y) < 0.0:
                nx, ny = -nx, -ny
        return (t.x, t.y, t.z, math.atan2(ny, nx))

    def camera_distance(self, tag_id, camera_frame='camera', max_age=0.5):
        stamp = self.fresh_tag(tag_id, max_age)
        if stamp is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(camera_frame, self.tag_frame(tag_id), stamp,
                                                 timeout=Duration(seconds=0.2))
        except TransformException:
            return None
        t = tf.transform.translation
        return math.sqrt(t.x * t.x + t.y * t.y + t.z * t.z)

    # ------------------------------------------------------------------ waiting
    def wait_for(self, predicate, timeout, period=0.05):
        start = time.monotonic()
        while rclpy.ok():
            if predicate():
                return True
            if time.monotonic() - start > timeout:
                return False
            time.sleep(period)
        raise MissionAborted()

    def sleep(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            time.sleep(0.02)
        if not rclpy.ok():
            raise MissionAborted()

    def wait_for_pose(self, timeout=30.0):
        ok = self.wait_for(lambda: self.robot_pose() is not None, timeout)
        if not ok:
            self.get_logger().error('No map->base_footprint TF')
        return ok

    # ------------------------------------------------------------------ navigation
    def goto(self, x, y, theta, timeout=None, tolerance=0.10):
        """Plan & drive to (x, y, theta) in the map frame. Returns True on success."""
        timeout = timeout or self.nav_timeout
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation = quat_from_yaw(float(theta))

        self.wait_for(lambda: self.goal_pub.get_subscription_count() > 0, 10.0)
        with self._lock:
            seq0 = self.nav_status_seq
        self.get_logger().info(f'goto ({x:.2f}, {y:.2f}, {theta:.2f})')
        self.goal_pub.publish(msg)

        # Wait for the navigation node to acknowledge the goal
        if not self.wait_for(lambda: self.nav_status_seq > seq0, 5.0):
            self.get_logger().warn('navigation_node did not acknowledge the goal')
            return False

        start = time.monotonic()
        while rclpy.ok():
            status = self.nav_status
            if status == 'FAILED':
                self.get_logger().warn('Navigation failed')
                return False
            if status == 'CANCELED':
                return False
            if status == 'SUCCEEDED':
                # Let the controller finish the final waypoint and heading
                self.wait_for(lambda: self.controller_idle, 15.0)
                pose = self.robot_pose()
                if pose is not None:
                    err = math.hypot(pose[0] - x, pose[1] - y)
                    self.get_logger().info(f'Arrived (pos err {err:.3f} m, '
                                           f'yaw err {wrap_to_pi(pose[2] - theta):.3f} rad)')
                return True
            if time.monotonic() - start > timeout:
                self.get_logger().warn('Navigation timeout')
                self.cancel_pub.publish(Empty())
                return False
            time.sleep(0.05)
        raise MissionAborted()

    def cancel_navigation(self):
        self.cancel_pub.publish(Empty())

    # ------------------------------------------------------------------ direct motion
    def stop(self):
        self.cmd_pub.publish(Twist())

    def publish_cmd(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def spin_in_place(self, angle=2.0 * math.pi, speed=1.2, frame='odom', timeout=20.0):
        """Rotate by `angle` (signed, rad) by integrating the yaw from TF."""
        last = self.lookup_pose(frame)
        if last is None:
            self.get_logger().warn(f'spin_in_place: no {frame} pose')
            return False
        turned = 0.0
        direction = 1.0 if angle >= 0 else -1.0
        target = abs(angle)
        start = time.monotonic()
        while rclpy.ok() and turned < target - 0.03:
            remaining = target - turned
            w = direction * max(0.4, min(speed, 2.0 * remaining))
            self.publish_cmd(0.0, w)
            time.sleep(0.05)
            pose = self.lookup_pose(frame)
            if pose is not None:
                turned += abs(wrap_to_pi(pose[2] - last[2]))
                last = pose
            if time.monotonic() - start > timeout:
                break
        self.stop()
        self.sleep(0.3)
        return turned >= target - 0.1

    def drive_straight(self, distance, speed=0.1, frame='odom', timeout=15.0):
        """Drive `distance` meters (negative = backwards) using odometry."""
        start_pose = self.lookup_pose(frame)
        if start_pose is None:
            return False
        direction = 1.0 if distance >= 0 else -1.0
        t0 = time.monotonic()
        while rclpy.ok():
            pose = self.lookup_pose(frame)
            if pose is None:
                continue
            travelled = math.hypot(pose[0] - start_pose[0], pose[1] - start_pose[1])
            remaining = abs(distance) - travelled
            if remaining <= 0.005 or time.monotonic() - t0 > timeout:
                break
            # keep the initial heading
            w = 2.0 * wrap_to_pi(start_pose[2] - pose[2])
            v = direction * max(0.04, min(speed, 1.5 * remaining))
            self.publish_cmd(v, w)
            time.sleep(0.05)
        self.stop()
        self.sleep(0.2)
        return True

    def turn_to(self, yaw, frame='map', tol=0.03, timeout=10.0):
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout:
            pose = self.lookup_pose(frame)
            if pose is None:
                time.sleep(0.05)
                continue
            err = wrap_to_pi(yaw - pose[2])
            if abs(err) < tol:
                break
            w = math.copysign(max(0.3, min(1.5, 2.5 * abs(err))), err)
            self.publish_cmd(0.0, w)
            time.sleep(0.05)
        self.stop()
        self.sleep(0.2)

    # ------------------------------------------------------------------ localization
    def set_initial_pose(self, x, y, yaw, xy_std=0.05, yaw_std=0.05):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation = quat_from_yaw(float(yaw))
        cov = [0.0] * 36
        cov[0] = cov[7] = xy_std * xy_std
        cov[35] = yaw_std * yaw_std
        msg.pose.covariance = cov
        # make sure the localization node is listening before sending the one-shot message
        self.wait_for(lambda: self.initpose_pub.get_subscription_count() > 0, 10.0)
        self.initpose_pub.publish(msg)
        self.get_logger().info(f'Initial pose set to ({x:.2f}, {y:.2f}, {yaw:.2f})')

    # ------------------------------------------------------------------ run
    def run(self):
        raise NotImplementedError


def run_mission(node_cls):
    rclpy.init()
    node = node_cls()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def worker():
        try:
            node.run()
        except MissionAborted:
            pass
        except Exception as exc:  # keep the node alive to show the error
            node.get_logger().error(f'Mission crashed: {exc!r}')
        finally:
            try:
                node.stop()
            except Exception:
                pass

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
