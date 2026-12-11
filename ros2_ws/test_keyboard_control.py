import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from forest_ugv_control.keyboard_controller import KeyState,KeyboardController,MAX_SPEED_MPS,WHEEL_RADIUS_M

s=KeyState()
r=s.speed/WHEEL_RADIUS_M
s.key('w',1.);assert s.values(1.1)[1]==[-r,r,-r,r]
s.key('s',2.);assert s.values(2.1)[1]==[r,-r,r,-r]
s.key('a',3.);assert s.values(3.1)[0]==[.35,.35,0.,0.]
assert s.values(4.)==([0.]*4,[0.]*4)
s.key('w',5.);s.key(' ',5.1);assert s.values(5.2)[1]==[0.]*4
for _ in range(40):s.key('+',6.)
assert s.speed==MAX_SPEED_MPS
s.key('w',7.);assert max(s.values(7.)[1])*WHEEL_RADIUS_M==MAX_SPEED_MPS

# Use isolated topics: this test does not command the robot.
rclpy.init(args=['--ros-args','-r','/ugv/keyboard:=/test/ugv_keyboard',
                '-r','/ugv/joint_command:=/test/ugv_joint_command'])
controller=KeyboardController();tester=Node('keyboard_test');received=[]
pub=tester.create_publisher(String,'/test/ugv_keyboard',10)
sub=tester.create_subscription(JointState,'/test/ugv_joint_command',lambda m:received.append(m),10)
def spin(duration,key=None):
    end=time.monotonic()+duration
    while time.monotonic()<end:
        if key is not None:pub.publish(String(data=key))
        rclpy.spin_once(controller,timeout_sec=.01)
        rclpy.spin_once(tester,timeout_sec=.01)
try:
    spin(2.,'w')
    assert any(list(m.velocity)==[-r,r,-r,r] for m in received),'Forward command missing'
    received.clear();spin(1.)
    assert any(list(m.velocity)==[0.]*4 for m in received),'Watchdog did not stop wheels'
    spin(.3,'a');received.clear();spin(.3,' ')
    assert any(list(m.velocity)==[0.]*4 for m in received),'Space did not stop wheels'
    print('PASS: ROS key conversion, mirrored wheel signs, speed limit, space and watchdog stop')
finally:
    tester.destroy_node();controller.destroy_node();rclpy.shutdown()

