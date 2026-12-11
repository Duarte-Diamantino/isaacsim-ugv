"""Check command transport locally in ROS; does not start robot simulation."""
import subprocess
import time
import rclpy
from sensor_msgs.msg import JointState
from forest_ugv_control.joint_command import validate

validate(['fl_steering'], [.2], False)
try:
    validate(['gpr_rx_tilt'], [1.0], False)
except ValueError:
    pass
else:
    raise AssertionError('Out-of-range GPR command accepted')
rclpy.init()
node=rclpy.create_node('workspace_transport_check')
received=[]
sub=node.create_subscription(JointState,'/ugv/joint_command',lambda m:received.append(m),10)
proc=subprocess.Popen(['ros2','run','forest_ugv_control','joint_command','--ros-args','-p','names:=[fl_steering]','-p','values:=[0.2]'])
try:
    deadline=time.monotonic()+40
    while not received and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.2)
    assert received, 'No command received within 40 s'
    assert received[0].name==['fl_steering'] and abs(received[0].position[0]-.2)<1e-6
    print('ROS command publish/subscribe and joint limits: PASS')
finally:
    proc.terminate()
    try:proc.wait(timeout=4)
    except subprocess.TimeoutExpired:proc.kill();proc.wait()
    node.destroy_node();rclpy.shutdown()
