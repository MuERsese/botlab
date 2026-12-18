"""Event 2 - Factory Patrol, levels 2 and 3.

Level 2 (level:=2): the robot starts at the mapping start pose (map origin by default).
    1. initialize localization at `initial_pose`
    2. visit the AprilTags in ascending ID order: drive to a point `approach_distance`
       in front of each tag (well inside the 50 cm camera range), stop, spin 360 deg
    3. return to the start pose

Level 3 (level:=3): the robot is placed at an unknown location.
    1. spin slowly until any known tag is detected and compute the robot pose from the
       saved tag pose (map frame) and the live observation (robot frame); seed the
       particle filter there and spin once more so it converges on the walls.
       Fallback: particle-filter global localization (uniform particles) while spinning.
    2. patrol as in level 2 (lowest ID first) and return to where the robot woke up.

Requires: map_server + localization_node, navigation_node (pose_source:=tf),
controller_node (use_localization:=true), the AprilTag pipeline, and a tags.yaml made by
tag_mapper during the level 1 exploration.
"""
import math
import os

import yaml

from mbot_competition.common import MissionNode, run_mission, wrap_to_pi


class PatrolNode(MissionNode):
    def __init__(self):
        super().__init__('patrol_node')
        self.declare_parameter('tags_file', os.path.expanduser(
            '~/mbot_ros_labs/src/mbot_competition/tags/tags.yaml'))
        self.declare_parameter('level', 2)
        self.declare_parameter('tag_ids', [0])              # [0] = every tag in the file
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
        self.declare_parameter('approach_distance', 0.30)
        self.declare_parameter('max_view_distance', 0.50)
        self.declare_parameter('spin_speed', 1.2)
        self.declare_parameter('return_home', True)
        self.declare_parameter('localize_timeout', 60.0)

        self.level = int(self.get_parameter('level').value)
        self.approach = float(self.get_parameter('approach_distance').value)
        self.max_view = float(self.get_parameter('max_view_distance').value)
        self.spin_speed = float(self.get_parameter('spin_speed').value)
        self.return_home = bool(self.get_parameter('return_home').value)
        self.localize_timeout = float(self.get_parameter('localize_timeout').value)
        self.initial_pose = [float(v) for v in self.get_parameter('initial_pose').value]

        path = os.path.expanduser(self.get_parameter('tags_file').value)
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        self.tags = {}
        for tag_id, instances in (data.get('tags') or {}).items():
            if instances:
                best = max(instances, key=lambda i: i.get('count', 0))
                self.tags[int(tag_id)] = best
        ids = [int(i) for i in self.get_parameter('tag_ids').value if int(i) > 0]
        self.patrol_ids = sorted(ids) if ids else sorted(self.tags)
        self.get_logger().info(f'Loaded {len(self.tags)} tags from {path}; patrol order {self.patrol_ids}')

    # ------------------------------------------------------------------ localization
    def pose_from_tag(self, tag_id):
        """Robot pose in the map computed from one live observation of a known tag."""
        obs = self.tag_in_frame(tag_id, 'base_footprint')
        known = self.tags.get(tag_id)
        if obs is None or known is None:
            return None
        bx, by, _, n_base = obs
        yaw = wrap_to_pi(known['normal_yaw'] - n_base)
        x = known['x'] - (math.cos(yaw) * bx - math.sin(yaw) * by)
        y = known['y'] - (math.sin(yaw) * bx + math.cos(yaw) * by)
        return x, y, yaw

    def search_for_tag(self, max_turn=4.0 * math.pi, speed=0.5):
        """Rotate slowly until a known tag is seen close enough. Returns its id or None."""
        last = self.lookup_pose('odom')
        turned = 0.0
        while turned < max_turn:
            for tag_id in self.tags:
                d = self.camera_distance(tag_id, max_age=0.3)
                if d is not None and d < 1.5:
                    self.stop()
                    self.sleep(0.5)  # let a still frame arrive
                    return tag_id
            self.publish_cmd(0.0, speed)
            self.sleep(0.05)
            pose = self.lookup_pose('odom')
            if pose is not None and last is not None:
                turned += abs(wrap_to_pi(pose[2] - last[2]))
            last = pose or last
        self.stop()
        return None

    def localize_unknown(self):
        self.get_logger().info('Level 3: localizing from an unknown start pose')
        if not self.wait_for(lambda: self.lookup_pose('odom') is not None, 20.0):
            self.get_logger().error('No odometry TF')
            return False

        tag_id = self.search_for_tag()
        if tag_id is not None:
            # Average a few observations of the tag for a better seed
            samples = []
            for _ in range(10):
                p = self.pose_from_tag(tag_id)
                if p is not None:
                    samples.append(p)
                self.sleep(0.1)
            if samples:
                x = sum(s[0] for s in samples) / len(samples)
                y = sum(s[1] for s in samples) / len(samples)
                yaw = math.atan2(sum(math.sin(s[2]) for s in samples),
                                 sum(math.cos(s[2]) for s in samples))
                self.get_logger().info(f'Tag {tag_id} seen: seeding localization at '
                                       f'({x:.2f}, {y:.2f}, {yaw:.2f})')
                self.set_initial_pose(x, y, yaw, xy_std=0.15, yaw_std=0.2)
                self.sleep(0.5)
                # One slow turn lets the particle filter lock onto the walls
                self.spin_in_place(2.0 * math.pi, speed=0.8)
                if self.wait_for(lambda: self.localization_converged, 5.0):
                    return True
                self.get_logger().warn('Tag-seeded localization did not converge, trying global')

        # Fallback: uniform particles over the whole map, rotate to collect evidence
        self.global_loc_pub.publish(self._empty())
        self.sleep(1.0)
        deadline = self.localize_timeout
        elapsed = 0.0
        while elapsed < deadline:
            self.spin_in_place(math.pi, speed=0.8)
            elapsed += 4.0
            if self.localization_converged:
                return True
        self.get_logger().error('Global localization did not converge')
        return self.robot_pose() is not None

    @staticmethod
    def _empty():
        from std_msgs.msg import Empty
        return Empty()

    # ------------------------------------------------------------------ patrol
    def approach_pose(self, tag, distance):
        n = tag['normal_yaw']
        x = tag['x'] + distance * math.cos(n)
        y = tag['y'] + distance * math.sin(n)
        return x, y, wrap_to_pi(n + math.pi)  # face the tag

    def visit_tag(self, tag_id):
        tag = self.tags.get(tag_id)
        if tag is None:
            self.get_logger().warn(f'Tag {tag_id} not in the tag map, skipping')
            return False

        arrived = False
        for d in (self.approach, self.approach + 0.08, self.approach - 0.05):
            x, y, th = self.approach_pose(tag, d)
            if self.goto(x, y, th):
                arrived = True
                break
        if not arrived:
            self.get_logger().warn(f'Could not reach tag {tag_id}')
            return False

        # Make sure the tag is really in view and close (< 50 cm); small search otherwise
        d = self.camera_distance(tag_id, max_age=1.0)
        if d is None:
            for turn in (0.4, -0.8, 0.4):
                self.spin_in_place(turn, speed=0.6)
                d = self.camera_distance(tag_id, max_age=1.0)
                if d is not None:
                    break
        if d is not None:
            self.get_logger().info(f'Tag {tag_id} in view at {d:.2f} m')
            if d > self.max_view:
                self.drive_straight(min(0.2, d - self.max_view + 0.1), speed=0.08)

        # Inspection: stop, rotate 360 degrees
        self.stop()
        self.sleep(0.5)
        self.get_logger().info(f'Surveying tag {tag_id}: 360 deg rotation')
        self.spin_in_place(2.0 * math.pi, speed=self.spin_speed)
        return True

    def run(self):
        self.sleep(1.0)
        if self.level >= 3:
            if not self.localize_unknown():
                return
        else:
            x, y, yaw = self.initial_pose
            self.set_initial_pose(x, y, yaw, xy_std=0.03, yaw_std=0.03)
        if not self.wait_for_pose(30.0):
            return

        home = self.robot_pose()
        self.get_logger().info(f'Start pose ({home[0]:.2f}, {home[1]:.2f}, {home[2]:.2f})')

        for tag_id in self.patrol_ids:
            self.get_logger().info(f'--- Patrol: tag {tag_id} ---')
            self.visit_tag(tag_id)

        if self.return_home:
            self.get_logger().info('Returning to the start pose')
            ok = self.goto(*home)
            pose = self.robot_pose()
            if pose is not None:
                self.get_logger().info(
                    f'Final pose error: dx={pose[0] - home[0]:+.3f} dy={pose[1] - home[1]:+.3f} '
                    f'dyaw={math.degrees(wrap_to_pi(pose[2] - home[2])):+.1f} deg (nav ok: {ok})')
        self.get_logger().info('Patrol complete')


def main():
    run_mission(PatrolNode)


if __name__ == '__main__':
    main()
