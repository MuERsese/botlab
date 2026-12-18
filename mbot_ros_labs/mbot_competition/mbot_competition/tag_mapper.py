"""Record AprilTag positions in the map frame while the map is being built.

Run it together with SLAM (Event 2 level 1 exploration, or the Event 3 mapping run).
Every fresh detection closer than `max_range` is transformed into the map frame and
merged into a per-ID list of "instances" (the same ID can appear on two crates in
Event 3). The result is written to a YAML file used by patrol_node / warehouse_node:

    tags:
      1:
      - {x: 1.23, y: -0.40, normal_yaw: 1.57, count: 42}

normal_yaw is the heading of the tag's face normal (pointing out of the tag towards
where it can be seen from) - the direction the robot approaches from.

Optionally the map is saved with nav2 map_saver_cli once /exploration_complete is true.
"""
import math
import os
import subprocess
import time

import yaml
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool

from mbot_competition.common import MissionNode, run_mission, wrap_to_pi


class TagMapper(MissionNode):
    def __init__(self):
        super().__init__('tag_mapper')
        self.declare_parameter('output', os.path.expanduser(
            '~/mbot_ros_labs/src/mbot_competition/tags/tags.yaml'))
        self.declare_parameter('tag_ids', list(range(1, 11)))
        self.declare_parameter('max_range', 1.0)
        self.declare_parameter('merge_radius', 0.25)
        self.declare_parameter('save_period', 5.0)
        self.declare_parameter('save_map_on_complete', '')  # map path (no extension) or ''

        self.output = os.path.expanduser(self.get_parameter('output').value)
        self.tag_ids = [int(i) for i in self.get_parameter('tag_ids').value]
        self.max_range = float(self.get_parameter('max_range').value)
        self.merge_radius = float(self.get_parameter('merge_radius').value)
        self.save_period = float(self.get_parameter('save_period').value)
        self.map_path = self.get_parameter('save_map_on_complete').value

        self.instances = {}  # id -> list of dict(x, y, nx, ny, w, count)
        self.last_stamp = {}
        self.map_saved = False
        self.exploration_complete = False
        self.create_subscription(Bool, '/exploration_complete', self._on_complete,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_complete(self, msg):
        self.exploration_complete = msg.data

    def add_observation(self, tag_id, x, y, normal_yaw, dist):
        w = 1.0 / max(dist, 0.1)
        lst = self.instances.setdefault(tag_id, [])
        for inst in lst:
            if math.hypot(inst['x'] - x, inst['y'] - y) < self.merge_radius:
                total = inst['w'] + w
                inst['x'] = (inst['x'] * inst['w'] + x * w) / total
                inst['y'] = (inst['y'] * inst['w'] + y * w) / total
                inst['nx'] += w * math.cos(normal_yaw)
                inst['ny'] += w * math.sin(normal_yaw)
                inst['w'] = total
                inst['count'] += 1
                return
        lst.append({'x': x, 'y': y, 'nx': w * math.cos(normal_yaw), 'ny': w * math.sin(normal_yaw),
                    'w': w, 'count': 1})
        self.get_logger().info(f'New tag instance: id {tag_id} at ({x:.2f}, {y:.2f})')

    def save(self):
        out = {'tags': {}}
        for tag_id, lst in sorted(self.instances.items()):
            out['tags'][tag_id] = [
                {'x': round(i['x'], 4), 'y': round(i['y'], 4),
                 'normal_yaw': round(math.atan2(i['ny'], i['nx']), 4),
                 'count': i['count']}
                for i in sorted(lst, key=lambda i: -i['count'])
            ]
        os.makedirs(os.path.dirname(self.output) or '.', exist_ok=True)
        tmp = self.output + '.tmp'
        with open(tmp, 'w') as f:
            yaml.safe_dump(out, f, sort_keys=True)
        os.replace(tmp, self.output)

    def save_map(self):
        if not self.map_path or self.map_saved:
            return
        path = os.path.expanduser(self.map_path)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        self.get_logger().info(f'Exploration complete, saving map to {path}')
        try:
            subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', path],
                           check=False, timeout=30)
        except Exception as exc:
            self.get_logger().error(f'map_saver_cli failed: {exc!r}')
        self.map_saved = True

    def run(self):
        try:
            self._loop()
        finally:
            if self.instances:
                self.save()

    def _loop(self):
        last_save = time.monotonic()
        while True:
            for tag_id in self.tag_ids:
                stamp = self.fresh_tag(tag_id, max_age=0.3)
                if stamp is None or self.last_stamp.get(tag_id) == stamp.nanoseconds:
                    continue
                self.last_stamp[tag_id] = stamp.nanoseconds
                dist = self.camera_distance(tag_id)
                if dist is None or dist > self.max_range:
                    continue
                pose = self.tag_in_frame(tag_id, 'map')
                if pose is None:
                    continue
                self.add_observation(tag_id, pose[0], pose[1], wrap_to_pi(pose[3]), dist)

            if time.monotonic() - last_save > self.save_period:
                self.save()
                last_save = time.monotonic()

            if self.exploration_complete and not self.map_saved:
                self.save()
                self.save_map()

            self.sleep(0.1)


def main():
    run_mission(TagMapper)


if __name__ == '__main__':
    main()
