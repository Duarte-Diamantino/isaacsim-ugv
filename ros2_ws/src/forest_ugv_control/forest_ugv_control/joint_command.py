import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

POSITION_LIMITS = {name: (-math.pi / 2, math.pi / 2)
                   for name in ['rr_steering', 'rl_steering', 'fr_steering', 'fl_steering']}
POSITION_LIMITS.update({name: (-math.pi / 6, math.pi / 6) for name in ['gpr_rx_tilt', 'gpr_tx_tilt']})
POSITION_LIMITS.update({name: (0, math.pi / 2) for name in ['gpr_rx_pol', 'gpr_tx_pol']})
WHEELS = ['rr_wheel_drive', 'rl_wheel_drive', 'fr_wheel_drive', 'fl_wheel_drive']

def validate(names, values, velocity):
    if len(names) != len(values) or not names or len(set(names)) != len(names):
        raise ValueError('Provide equally sized, nonempty names/values arrays with unique names.')
    for name, value in zip(names, values):
        if not math.isfinite(value):
            raise ValueError('Commands must be finite.')
        if velocity:
            if name not in WHEELS:
                raise ValueError('Velocity mode is configured only for wheel_drive joints.')
        elif name not in POSITION_LIMITS or not POSITION_LIMITS[name][0] <= value <= POSITION_LIMITS[name][1]:
            raise ValueError(f'Unknown joint or position outside USD limits: {name}')

class JointCommand(Node):
    def __init__(self):
        super().__init__('ugv_joint_command')
        self.declare_parameter('names', list(POSITION_LIMITS))
        self.declare_parameter('values', [0.0] * len(POSITION_LIMITS))
        self.declare_parameter('velocity', False)
        self.names = list(self.get_parameter('names').value)
        self.values = list(self.get_parameter('values').value)
        self.velocity = self.get_parameter('velocity').value
        validate(self.names, self.values, self.velocity)
        self.publisher = self.create_publisher(JointState, '/ugv/joint_command', 10)
        self.timer = self.create_timer(0.05, self.publish)
        self.get_logger().info(f'Publishing {self.names}; units: rad or rad/s')

    def publish(self, stop=False):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        if self.velocity:
            msg.velocity = [0.0] * len(self.names) if stop else self.values
        else:
            msg.position = self.values
        self.publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = JointCommand()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            if node.velocity and rclpy.ok():
                node.publish(stop=True)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
