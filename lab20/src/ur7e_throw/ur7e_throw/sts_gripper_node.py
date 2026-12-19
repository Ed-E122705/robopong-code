"""ROS 2 node for the custom STS3215 gripper: services and a command topic.

    ros2 run ur7e_throw sts_gripper_node                         # real gripper, /dev/ttyACM0
    ros2 run ur7e_throw sts_gripper_node --ros-args -p sim:=true # simulated servos, no hardware

Services (std_srvs/Trigger, answer when the move has finished):
    /toggle_gripper       open if closed, close if open (same name/type as the course Hand-E node)
    /open_gripper
    /close_gripper
    /gripper_torque_off   fingers go limp: anything held DROPS

Topics:
    /gripper/command  std_msgs/String in:  open | close | toggle | off
    /gripper/state    std_msgs/String out (latched): open | closed | holding | off | error: ...
                      "holding" = the fingers stalled on something before reaching the close position.

Parameters:
    config         YAML with the gripper: section (default: the installed config/sts_gripper.yaml)
    port           overrides gripper.sts.port
    speed_percent  open/close speed, default 100 (fastest: full speed, max acceleration and torque)
    sim            true = simulated servos (sim_ball: true puts a ball between them)

This node owns the serial port. Do not run it while fitted_throw / pick_throw / aruco_throw use
the STS gripper themselves: two processes on /dev/ttyACM0 garble each other's packets.
On shutdown the torque is left as it is, so a held ball is not dropped.
"""

import threading

from .hande import GripperError

COMMANDS = ('open', 'close', 'toggle', 'off')


class GripperController:
    """The node's behaviour without ROS: every command is serialised under one lock."""

    def __init__(self, gripper, gc, speed_percent=100.0):
        if not 0 < speed_percent <= 100:
            raise ValueError('speed_percent must be in (0, 100]')
        self.gripper = gripper
        self.gc = gc
        self.speed = max(1, round(speed_percent / 100 * 255))
        self.state = 'unknown'
        self._lock = threading.Lock()

    def start(self):
        """Torque on holding the current pose (no movement); work out whether it is open or closed."""
        with self._lock:
            self.gripper.require_active()
            mid = (self.gc.open_count + self.gc.closed_count) / 2
            self.state = 'closed' if self.gripper.get('POS') > mid else 'open'
            return self.state

    def command(self, name):
        """Run one command. Returns (ok, message); never raises for gripper problems."""
        name = (name or '').strip().lower()
        if name not in COMMANDS:
            return False, f'unknown gripper command {name!r}; use one of {", ".join(COMMANDS)}'
        with self._lock:
            try:
                if name == 'toggle':
                    name = 'open' if self.state in ('closed', 'holding') else 'close'
                if name == 'off':
                    self.gripper.release_torque()
                    self.state = 'off'
                    return True, 'torque off: fingers limp'
                if self.gripper.get('STA') != 3:          # after 'off' (or a failure): torque back on
                    self.gripper.require_active()
                if name == 'open':
                    obj = self.gripper.move(self.gc.open_count, self.speed)
                    self.state = 'open'
                    return True, 'opened' if obj == 3 else 'open: a finger stalled before the open position'
                obj = self.gripper.move(self.gc.closed_count, self.speed, fast=True)
                self.state = 'closed' if obj == 3 else 'holding'
                return True, 'closed' if obj == 3 else 'closed on an object (fingers stalled): holding'
            except (GripperError, OSError) as exc:
                self.state = f'error: {exc}'
                return False, str(exc)


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from .sts_gripper import StsGripper, load_gripper_section, sts_config_from_dict

    class StsGripperNode(Node):
        def __init__(self):
            super().__init__('sts_gripper')
            self.declare_parameter('config', '')
            self.declare_parameter('port', '')
            self.declare_parameter('speed_percent', 100.0)
            self.declare_parameter('sim', False)
            self.declare_parameter('sim_ball', False)
            config = self.get_parameter('config').value
            if not config:
                from ament_index_python.packages import get_package_share_directory
                config = f"{get_package_share_directory('ur7e_throw')}/config/sts_gripper.yaml"
            gc = load_gripper_section(config, self.get_parameter('port').value or None)
            if self.get_parameter('sim').value:
                from .sts_sim import make_sim_gripper
                gripper = make_sim_gripper(gc, ball=self.get_parameter('sim_ball').value)
                self.get_logger().warning('SIMULATED gripper: no hardware is commanded')
            else:
                gripper = StsGripper(sts_config_from_dict(gc.sts))
            self.controller = GripperController(gripper, gc, float(self.get_parameter('speed_percent').value))
            self.state_pub = self.create_publisher(
                String, '/gripper/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            state = self.controller.start()
            self.get_logger().info(f'Gripper ready on {gc.sts["port"]}, torque on, {state}. '
                                   f'Config {config}')
            self.publish_state()
            for service, cmd in (('/toggle_gripper', 'toggle'), ('/open_gripper', 'open'),
                                 ('/close_gripper', 'close'), ('/gripper_torque_off', 'off')):
                self.create_service(Trigger, service, self._service(cmd))
            self.create_subscription(String, '/gripper/command', self.on_command, 10)

        def publish_state(self):
            self.state_pub.publish(String(data=self.controller.state))

        def run(self, cmd, source):
            ok, message = self.controller.command(cmd)
            text = f'{source} {cmd!r}: {message} -> state {self.controller.state}'
            if ok:
                self.get_logger().info(text)
            else:
                self.get_logger().error(text)
            self.publish_state()
            return ok, message

        def _service(self, cmd):
            def callback(request, response):
                response.success, response.message = self.run(cmd, 'service')
                return response
            return callback

        def on_command(self, msg):
            self.run(msg.data, 'topic')

        def close(self):
            self.controller.gripper.close()

    rclpy.init(args=args)
    node = None
    try:
        try:
            node = StsGripperNode()
        except (GripperError, ValueError) as exc:     # bad config, no port, servo / limit problems
            print(f'sts_gripper: {exc}')
            raise SystemExit(1)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
