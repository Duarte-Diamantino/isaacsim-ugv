import json,time,rclpy
from sensor_msgs.msg import JointState
rclpy.init();node=rclpy.create_node('wsl_sim_state_check')
received=[]
sub=node.create_subscription(JointState,'/ugv/joint_states',lambda msg:received.append(msg),10)
deadline=time.monotonic()+110
while not received and time.monotonic()<deadline:
    rclpy.spin_once(node,timeout_sec=.2)
result={'received':len(received)}
if received:result['names']=received[-1].name
with open('/mnt/c/isaacsim/ros2_ws/wsl_sim_result.json','w') as f:json.dump(result,f)
print('WSL_SIM_RESULT',result,flush=True)
node.destroy_node();rclpy.shutdown()
assert received,'No states received from Isaac Sim in WSL'
