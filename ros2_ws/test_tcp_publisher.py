import os,sys,glob,time
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.services.pip_archive-*/pip_prebundle'))
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle'))
base='C:/isaacsim/exts/isaacsim.ros2.bridge/jazzy'
sys.path.insert(0,base+'/rclpy');dll=os.add_dll_directory(base+'/lib')
import rclpy
from sensor_msgs.msg import JointState
rclpy.init();node=rclpy.create_node('tcp_transport_test')
pub=node.create_publisher(JointState,'/dds_transport_probe',10)
deadline=time.monotonic()+60
while time.monotonic()<deadline:
 msg=JointState();msg.name=['tcp_test'];msg.position=[.123];pub.publish(msg)
 rclpy.spin_once(node,timeout_sec=.1)
node.destroy_node();rclpy.shutdown()
