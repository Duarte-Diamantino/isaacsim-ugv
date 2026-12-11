import os,sys,time,json
import glob
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.services.pip_archive-*/pip_prebundle'))
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle'))
base='C:/isaacsim/exts/isaacsim.ros2.bridge/jazzy'
sys.path.insert(0,base+'/rclpy')
dll=os.add_dll_directory(base+'/lib')
import rclpy
from sensor_msgs.msg import JointState
rclpy.init();node=rclpy.create_node('windows_ros_probe')
messages=[]
sub=node.create_subscription(JointState,'/ugv/joint_states',lambda m:messages.append(m),10)
deadline=time.monotonic()+15
while time.monotonic()<deadline:
    rclpy.spin_once(node,timeout_sec=.1)
print(json.dumps({'topics':node.get_topic_names_and_types(),'states':len(messages)}),flush=True)
node.destroy_node();rclpy.shutdown()
