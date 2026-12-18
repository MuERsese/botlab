"""ROS interface for the forklift servo (Dynamixel X-series through mbot_servo_lib).

    sub /forklift/command  std_msgs/String   "down" | "carry" | "stack" | "release" | "<counts>"
    pub /forklift/state    std_msgs/String   "moving:<name>" | "idle:<name>" | "error:<text>"

The named positions are servo counts (single-turn position mode, 0-4095) and depend on
how the fork is mounted - calibrate them with mbot_servo_lib/tests/position_degrees.py
and put them in config/competition.yaml:

    down    : fork on the floor, ready to slide into a pallet
    carry   : crate lifted just enough to clear the floor
    stack   : crate lifted above the height of another crate
    release : slightly below `stack`, puts the carried crate down on the one below

If the servo library is not installed the node runs in dry-run mode (logs only), so the
mission can be tested without the forklift.
"""
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

try:
    from mbot_servo_library import initialize_GPIO, close_GPIO, GPIOPacketHandler
    from mbot_servo_library.xseries_wrapper import BAUDRATE, PortHandler, Servo
    HAVE_SERVO = True
except Exception:  # pragma: no cover - depends on the robot
    HAVE_SERVO = False


class ForkliftNode(Node):
    def __init__(self):
        super().__init__('forklift_node')
        self.declare_parameter('servo_id', 1)
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('speed', 150)            # profile velocity units (0.229 rpm)
        self.declare_parameter('tolerance', 20)         # counts
        self.declare_parameter('move_timeout', 8.0)
        self.declare_parameter('positions.down', 1000)
        self.declare_parameter('positions.carry', 1400)
        self.declare_parameter('positions.stack', 2600)
        self.declare_parameter('positions.release', 2300)
        self.declare_parameter('dry_run', False)

        self.positions = {
            name: int(self.get_parameter(f'positions.{name}').value)
            for name in ('down', 'carry', 'stack', 'release')
        }
        self.tolerance = int(self.get_parameter('tolerance').value)
        self.move_timeout = float(self.get_parameter('move_timeout').value)
        self.state_pub = self.create_publisher(String, '/forklift/state', 10)
        self.create_subscription(String, '/forklift/command', self.on_command, 10)

        self.servo = None
        self.port = None
        self.busy = threading.Lock()
        dry = bool(self.get_parameter('dry_run').value) or not HAVE_SERVO
        if not dry:
            try:
                initialize_GPIO()
                self.port = PortHandler(self.get_parameter('port').value)
                self.port.openPort()
                self.port.setBaudRate(BAUDRATE)
                time.sleep(0.5)
                self.servo = Servo(int(self.get_parameter('servo_id').value), self.port,
                                   GPIOPacketHandler())
                self.servo.disable_torque()
                self.servo.set_control_mode('position')
                self.servo.enable_torque()
                self.servo.set_pos_ctl_speed(int(self.get_parameter('speed').value))
                self.get_logger().info('Forklift servo ready')
            except Exception as exc:
                self.get_logger().error(f'Servo init failed ({exc!r}), running dry')
                self.servo = None
        else:
            self.get_logger().warn('Forklift running in dry-run mode')
        self.publish_state('idle:init')

    def publish_state(self, text):
        msg = String()
        msg.data = text
        self.state_pub.publish(msg)

    def on_command(self, msg):
        name = msg.data.strip().lower()
        if name in self.positions:
            goal = self.positions[name]
        else:
            try:
                goal = int(name)
            except ValueError:
                self.publish_state(f'error:unknown command {name}')
                return
        threading.Thread(target=self.move, args=(name, goal), daemon=True).start()

    def move(self, name, goal):
        with self.busy:
            self.publish_state(f'moving:{name}')
            self.get_logger().info(f'Fork -> {name} ({goal})')
            if self.servo is None:
                time.sleep(1.0)
                self.publish_state(f'idle:{name}')
                return
            try:
                self.servo.set_position(goal)
                start = time.monotonic()
                while time.monotonic() - start < self.move_timeout:
                    time.sleep(0.1)
                    pos = self.servo.get_position()
                    if pos is not None and abs(pos - goal) <= self.tolerance:
                        break
                self.publish_state(f'idle:{name}')
            except Exception as exc:
                self.get_logger().error(f'Fork move failed: {exc!r}')
                self.publish_state(f'error:{exc}')

    def shutdown(self):
        if self.port is not None:
            try:
                self.port.closePort()
                close_GPIO()
            except Exception:
                pass


def main():
    rclpy.init()
    node = ForkliftNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
