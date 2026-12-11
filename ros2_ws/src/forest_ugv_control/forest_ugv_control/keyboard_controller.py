import math
import time
import sys
import json
from pathlib import Path
sys.path.insert(0, '/mnt/c/isaacsim/ros2_ws')
from autonomy_runtime import Autonomy
from state_io import write_snapshot
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float64, String
from sensor_msgs.msg import JointState
from .joint_command import POSITION_LIMITS

WHEELS=['fl_wheel_drive','fr_wheel_drive','rl_wheel_drive','rr_wheel_drive']
STEERING=['fl_steering','fr_steering','rl_steering','rr_steering']
MODES = {'1': 'dianteira', '2': 'diagonais', '3': 'caranguejo', '4': 'circulo'}
SIDEWAYS = math.pi / 2
WHEEL_RADIUS_M = 0.075
MAX_SPEED_MPS = 13.0 / 3.6
DEFAULT_SPEED_MPS = 0.5
# Wheelbase and track measured between wheel centres in the A012 USD.
PIVOT_ANGLE = math.atan2(0.530, 0.312)
SERVOS = ('gpr_rx_tilt', 'gpr_tx_tilt', 'gpr_rx_pol', 'gpr_tx_pol')

class KeyState:
    def __init__(self,speed=DEFAULT_SPEED_MPS,angle=.35,timeout=.6):
        self.speed=speed;self.angle=angle;self.timeout=timeout
        self.motion=(0.,0.);self.last=-math.inf
        self.mode = '1'
        self.diagonal = 0

    def key(self,key,now):
        moves={'w':(1,0),'s':(-1,0),'a':(1,1),'d':(1,-1),'z':(-1,1),'c':(-1,-1),
               ' ':(0,0),'x':(0,0)}
        if self.mode == '3' and key in ('s', 'd', 'z', 'c'):
            return False
        if self.mode == '2':
            if key in ('a', 'd'):
                self.diagonal = 1 if key == 'a' else -1
                return True
            if key in ('z', 'c'):
                return False
        if key in MODES:
            if key != self.mode:
                self.mode = key
                self.motion = (0., 0.)
        elif key in moves:
            self.motion=moves[key];self.last=now
        elif key in ('+','='):
            self.speed=min(MAX_SPEED_MPS,self.speed+.25)
        elif key=='-':
            self.speed=max(0.,self.speed-.25)
        else:return False
        return True

    def values(self,now):
        forward,turn=self.motion if now-self.last<=self.timeout else (0.,0.)
        wheel_rate = self.speed / WHEEL_RADIUS_M
        if self.mode == '3':
            if turn:
                front = -turn * SIDEWAYS
                return [front, front, -front, -front], [0.] * 4
            speed = -forward * wheel_rate
            return [SIDEWAYS] * 4, [speed, -speed, speed, -speed]
        if self.mode == '4':
            speed = -turn * wheel_rate
            return [-PIVOT_ANGLE, PIVOT_ANGLE, PIVOT_ANGLE, -PIVOT_ANGLE], [speed] * 4
        if self.mode == '2':
            speed = -forward * wheel_rate
            return [self.diagonal * self.angle] * 4, [speed, -speed, speed, -speed]
        # The vehicle's driving front is -X; left/right wheel axes are mirrored.
        speed=-forward*wheel_rate
        front = turn * self.angle
        return [front, front, 0., 0.], [speed,-speed,speed,-speed]

class KeyboardController(Node):
    def __init__(self):
        super().__init__('ugv_keyboard_controller')
        # Only one controller may own the joint output in this WSL instance.
        import fcntl
        self.owner_lock=open('/tmp/forest_ugv_controller.lock','w')
        fcntl.flock(self.owner_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        self.autonomy=Autonomy()
        self.nav_root=Path('/mnt/c/isaacsim/ros2_ws')
        self.command_seen=time.time()
        self.last_status=0.
        self.joints_seen=-math.inf
        self.control_sub=self.create_subscription(String,'/ugv/control_mode',self.control_mode,10)
        self.goal_sub=self.create_subscription(PoseStamped,'/ugv/goal',self.goal,10)
        self.nav_pub=self.create_publisher(String,'/ugv/navigation_status',10)
        self.declare_parameter('wheel_speed',DEFAULT_SPEED_MPS / WHEEL_RADIUS_M)
        self.declare_parameter('speed_mps',self.get_parameter('wheel_speed').value * WHEEL_RADIUS_M)
        self.declare_parameter('steering_angle',.35)
        self.declare_parameter('timeout',.6)
        speed=float(self.get_parameter('speed_mps').value)
        angle=float(self.get_parameter('steering_angle').value)
        timeout=float(self.get_parameter('timeout').value)
        if not (math.isfinite(speed) and 0<=speed<=MAX_SPEED_MPS and math.isfinite(angle) and 0<=angle<=.7
                and math.isfinite(timeout) and .1<=timeout<=2):
            raise ValueError('Invalid speed, steering_angle or timeout')
        self.state=KeyState(speed,angle,timeout)
        self.speed_pub=self.create_publisher(Float64,'/ugv/speed_mps',10)
        self.speed_sub=self.create_subscription(Float64,'/ugv/set_speed_mps',self.set_speed,10)
        self.report_speed()
        self.servo_targets = {}
        self.selected_servo = 0
        self.servo_states = {}
        self.servo_sub = self.create_subscription(JointState, '/ugv/joint_states', self.on_joint_states, 10)
        self.pub=self.create_publisher(JointState,'/ugv/joint_command',10)
        self.sub=self.create_subscription(String,'/ugv/keyboard',self.on_key,10)
        self.timer=self.create_timer(.05,self.publish)
        self.get_logger().info('/ugv/keyboard -> /ugv/joint_command; timeout %.2fs' % timeout)

    def report_speed(self):
        self.get_logger().info(f'Velocidade selecionada: {self.state.speed:.2f} m/s ({3.6*self.state.speed:.1f} km/h)')

    def set_speed(self,msg):
        if not math.isfinite(msg.data):
            self.get_logger().warning('Velocidade inválida')
            return
        self.state.speed = min(MAX_SPEED_MPS, max(0., msg.data))
        self.report_speed()

    def on_key(self,msg):
        # Any keyboard action takes ownership back and cancels the old goal.
        if self.autonomy.enabled:
            self.autonomy.cancel()
            self.state.motion=(0.,0.)
        if msg.data in ('5', '6', '7', '8'):
            self.selected_servo = int(msg.data) - 5
            self.get_logger().info(f'Servo: {SERVOS[self.selected_servo]}')
            return
        if msg.data in ('u', 'i', '0'):
            name = SERVOS[self.selected_servo]
            current = self.servo_targets.get(name, self.servo_states.get(name))
            if current is None and msg.data != '0':
                self.get_logger().warning(f'A aguardar a posição de {name}')
                return
            target = 0. if msg.data == '0' else current + math.radians(5 if msg.data == 'i' else -5)
            lower, upper = POSITION_LIMITS[name]
            self.servo_targets[name] = min(upper, max(lower, target))
            self.get_logger().info(f'{name}: {math.degrees(self.servo_targets[name]):.1f} graus')
            return
        previous_mode = self.state.mode
        self.state.key(msg.data,time.monotonic())
        if msg.data in ('+', '=', '-'):
            self.report_speed()
        if self.state.mode != previous_mode:
            self.get_logger().info(f'Direcao: {MODES[self.state.mode]}')

    def on_joint_states(self, msg):
        received={name:pos for name,pos in zip(msg.name,msg.position) if math.isfinite(pos)}
        if all(name in received for name in STEERING):
            self.joints_seen=time.monotonic()
        self.servo_states.update((name, pos) for name, pos in zip(msg.name, msg.position)
                                 if math.isfinite(pos))

    def control_mode(self,msg):
        if msg.data=='manual':
            self.autonomy.cancel()
        elif msg.data=='auto':
            self.arm_autonomy()
        self.state.motion=(0.,0.)

    def arm_autonomy(self):
        self.autonomy.angles=[self.servo_states.get(name,value) for name,value in zip(STEERING,self.autonomy.angles)]
        self.autonomy.mode=self.state.mode
        self.autonomy.enabled=True
        self.autonomy.last_plan=0.

    def goal(self,msg):
        p=msg.pose.position
        if msg.header.frame_id!='World' or not all(math.isfinite(v) and abs(v)<=60 for v in (p.x,p.y)):
            self.get_logger().warning('Destino rejeitado: usar World, dentro de -60 a 60 m')
            return
        self.autonomy.goal=[p.x,p.y]
        self.autonomy.last_plan=0.

    def publish(self,stop=False):
        if not stop:
            try:
                command=json.loads((self.nav_root/'navigation_command.json').read_text())
                stamp=command['timestamp']
                if stamp>self.command_seen and 0<=time.time()-stamp<2.:
                    self.command_seen=stamp
                    if command['mode']=='manual':
                        self.autonomy.cancel()
                    elif command['mode']=='auto':
                        if 'waypoints' in command:
                            self.autonomy.start_mission(command['waypoints'])
                            self.arm_autonomy()
                        else:
                            target=command['goal']
                            if len(target)==2 and all(math.isfinite(v) and abs(v)<=60 for v in target):
                                self.autonomy.cancel()
                                self.autonomy.goal=target
                                self.arm_autonomy()
                    self.state.motion=(0.,0.)
            except (OSError,ValueError,KeyError,TypeError):
                pass
        self.speed_pub.publish(Float64(data=self.state.speed))
        angles,speeds=([0.]*4,[0.]*4) if stop else self.state.values(time.monotonic())
        if not stop:
            autonomous=self.autonomy.step(self.servo_states,time.monotonic()-self.joints_seen)
            if autonomous is not None:
                angles,speeds=autonomous
        self.nav_pub.publish(String(data=json.dumps(self.autonomy.status())))
        if time.monotonic()-self.last_status>.25:
            status=self.autonomy.status()
            write_snapshot(self.nav_root/'navigation_status.json',status)
            self.last_status=time.monotonic()
        for names,field,values in [(STEERING,'position',angles),(WHEELS,'velocity',speeds)]:
            if field == 'position' and not stop:
                names = names + list(self.servo_targets)
                values = values + list(self.servo_targets.values())
            msg=JointState();msg.header.stamp=self.get_clock().now().to_msg();msg.name=names
            setattr(msg,field,values);self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=KeyboardController();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node:
            if rclpy.ok():
                for _ in range(3):node.publish(stop=True)
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
