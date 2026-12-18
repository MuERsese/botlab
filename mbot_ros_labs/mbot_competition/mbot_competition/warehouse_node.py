"""Event 3 - Warehouse Challenge: pick up the green crates and stack them on the red
crate with the same ID pair (1-2, 3-4, 5-6, 7-8).

Before the run, map the arena (mbot_slam or slam_toolbox) with tag_mapper running so
that tags.yaml contains both crates of every pair (the same ID appears twice). The crate
whose tag is inside the red start zone is the red (target) crate, the other one is the
green (source) crate. Odd IDs mark the faces with forklift slots, so both pick-up and
drop-off approach the odd tag face.

For every pair:
  1. fork down, drive to a pre-grasp pose in front of the green crate's odd tag
  2. visual servoing on the live tag pose until the fork is inserted, lift to "carry",
     back out
  3. fork to "stack", drive to a pre-place pose in front of the red crate's odd tag
  4. approach (visual servoing if the tag is still visible above the carried crate,
     otherwise straight line on the localized pose), lower to "release", back out

Requires: map_server + localization_node, navigation_node, controller_node, the AprilTag
pipeline and forklift_node.
"""
import math
import os
import time

import yaml
from std_msgs.msg import String

from mbot_competition.common import MissionNode, run_mission, wrap_to_pi


class WarehouseNode(MissionNode):
    def __init__(self):
        super().__init__('warehouse_node')
        self.declare_parameter('tags_file', os.path.expanduser(
            '~/mbot_ros_labs/src/mbot_competition/tags/tags.yaml'))
        self.declare_parameter('pairs', [1, 3, 5, 7])           # odd (fork side) tag of each pair
        self.declare_parameter('red_zone', [0.0, 0.0, 0.8])     # x, y, radius of the red start area
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
        self.declare_parameter('pre_grasp_distance', 0.45)
        self.declare_parameter('insert_distance', 0.13)         # tag x in base_footprint when fork is in
        self.declare_parameter('pre_place_distance', 0.50)
        self.declare_parameter('place_distance', 0.16)
        self.declare_parameter('approach_speed', 0.06)
        self.declare_parameter('backoff_distance', 0.30)

        p = self.get_parameter
        self.pairs = [int(i) for i in p('pairs').value]
        self.red_zone = [float(v) for v in p('red_zone').value]
        self.initial_pose = [float(v) for v in p('initial_pose').value]
        self.pre_grasp = float(p('pre_grasp_distance').value)
        self.insert = float(p('insert_distance').value)
        self.pre_place = float(p('pre_place_distance').value)
        self.place = float(p('place_distance').value)
        self.approach_speed = float(p('approach_speed').value)
        self.backoff = float(p('backoff_distance').value)

        path = os.path.expanduser(p('tags_file').value)
        with open(path) as f:
            self.tag_map = (yaml.safe_load(f) or {}).get('tags') or {}
        self.tag_map = {int(k): v for k, v in self.tag_map.items()}
        self.get_logger().info(f'Loaded tag map with ids {sorted(self.tag_map)}')

        self.fork_state = ''
        self.fork_pub = self.create_publisher(String, '/forklift/command', 10)
        self.create_subscription(String, '/forklift/state', self._on_fork, 10)

    # ------------------------------------------------------------------ forklift
    def _on_fork(self, msg):
        self.fork_state = msg.data

    def fork(self, name, timeout=10.0):
        self.wait_for(lambda: self.fork_pub.get_subscription_count() > 0, 5.0)
        self.fork_state = ''
        msg = String()
        msg.data = name
        self.fork_pub.publish(msg)
        ok = self.wait_for(lambda: self.fork_state == f'idle:{name}' or
                           self.fork_state.startswith('error'), timeout)
        if not ok or self.fork_state.startswith('error'):
            self.get_logger().warn(f'Fork "{name}" did not finish ({self.fork_state})')
            return False
        return True

    # ------------------------------------------------------------------ crates
    def split_crates(self, tag_id):
        """Return (red_instance, green_instance) for a tag id, either may be None."""
        instances = self.tag_map.get(tag_id) or []
        if not instances:
            return None, None
        cx, cy, r = self.red_zone

        def dist(i):
            return math.hypot(i['x'] - cx, i['y'] - cy)

        ordered = sorted(instances, key=dist)
        red = ordered[0] if dist(ordered[0]) <= r else None
        others = [i for i in ordered if i is not red]
        green = max(others, key=dist) if others else None
        return red, green

    @staticmethod
    def pose_in_front(inst, distance):
        n = inst['normal_yaw']
        return (inst['x'] + distance * math.cos(n), inst['y'] + distance * math.sin(n),
                wrap_to_pi(n + math.pi))

    def servo_to_tag(self, tag_id, stop_x, timeout=25.0):
        """Visual servoing: drive towards the live tag until it is `stop_x` m ahead of the
        robot base. Finishes blind with odometry if the tag leaves the view when close."""
        t0 = time.monotonic()
        last_x = None
        lost_since = None
        while time.monotonic() - t0 < timeout:
            obs = self.tag_in_frame(tag_id, 'base_footprint', max_age=0.3)
            if obs is not None:
                lost_since = None
                x, y = obs[0], obs[1]
                last_x = x
                if x <= stop_x:
                    break
                bearing = math.atan2(y, x)
                # also align with the face normal so the fork enters straight
                face_err = wrap_to_pi(obs[3] + math.pi)  # robot heading error w.r.t. face
                w = 2.0 * bearing + 0.5 * face_err
                v = self.approach_speed if abs(bearing) < 0.25 else 0.02
                v = min(v, max(0.02, 0.5 * (x - stop_x)))
                self.publish_cmd(v, max(-0.8, min(0.8, w)))
            else:
                if lost_since is None:
                    lost_since = time.monotonic()
                if last_x is not None and last_x < stop_x + 0.20:
                    # tag too close for the camera: finish the last few cm blind
                    self.drive_straight(max(0.0, last_x - stop_x), speed=0.04)
                    break
                self.stop()
                if time.monotonic() - lost_since > 2.0:
                    self.get_logger().warn(f'Lost tag {tag_id} during approach')
                    return False
            self.sleep(0.05)
        self.stop()
        return True

    def approach_blind(self, inst, stop_distance, timeout=20.0):
        """Straight approach to the tag using the localized pose (camera may be blocked)."""
        pose = self.robot_pose()
        if pose is not None:
            self.turn_to(math.atan2(inst['y'] - pose[1], inst['x'] - pose[0]))
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            pose = self.robot_pose()
            if pose is None:
                self.sleep(0.05)
                continue
            d = math.hypot(inst['x'] - pose[0], inst['y'] - pose[1])
            if d <= stop_distance:
                break
            bearing = wrap_to_pi(math.atan2(inst['y'] - pose[1], inst['x'] - pose[0]) - pose[2])
            self.publish_cmd(min(self.approach_speed, max(0.02, 0.5 * (d - stop_distance))),
                             2.0 * bearing)
            self.sleep(0.05)
        self.stop()

    # ------------------------------------------------------------------ steps
    def pick(self, tag_id, green):
        self.get_logger().info(f'Picking green crate {tag_id}/{tag_id + 1}')
        self.fork('down')
        x, y, th = self.pose_in_front(green, self.pre_grasp)
        if not self.goto(x, y, th):
            return False
        if not self.wait_for(lambda: self.fresh_tag(tag_id, 0.5) is not None, 2.0):
            for turn in (0.3, -0.6, 0.3):
                self.spin_in_place(turn, speed=0.5)
                if self.fresh_tag(tag_id, 0.5) is not None:
                    break
        if not self.servo_to_tag(tag_id, self.insert):
            self.drive_straight(-self.backoff)
            return False
        self.fork('carry')
        self.sleep(0.5)
        self.drive_straight(-self.backoff, speed=0.08)
        return True

    def place(self, tag_id, red):
        self.get_logger().info(f'Stacking onto red crate {tag_id}/{tag_id + 1}')
        self.fork('stack')
        x, y, th = self.pose_in_front(red, self.pre_place)
        if not self.goto(x, y, th):
            return False
        if self.wait_for(lambda: self.fresh_tag(tag_id, 0.5) is not None, 1.5):
            ok = self.servo_to_tag(tag_id, self.place)
        else:
            ok = False
        if not ok:
            self.approach_blind(red, self.place)
        self.fork('release')
        self.sleep(0.5)
        self.drive_straight(-self.backoff, speed=0.08)
        self.fork('down')
        return True

    def run(self):
        self.sleep(1.0)
        x, y, yaw = self.initial_pose
        self.set_initial_pose(x, y, yaw, xy_std=0.03, yaw_std=0.03)
        if not self.wait_for_pose(30.0):
            return
        home = self.robot_pose()

        stacked = 0
        for tag_id in self.pairs:
            red, green = self.split_crates(tag_id)
            if red is None or green is None:
                self.get_logger().warn(f'Pair {tag_id}/{tag_id + 1}: need both crates in the tag map, skipping')
                continue
            if not self.pick(tag_id, green):
                self.get_logger().warn(f'Pick of {tag_id} failed, skipping')
                continue
            if self.place(tag_id, red):
                stacked += 1

        self.get_logger().info(f'Warehouse run finished: {stacked} crate(s) stacked. Returning home.')
        self.fork('down')
        self.goto(*home)


def main():
    run_mission(WarehouseNode)


if __name__ == '__main__':
    main()
