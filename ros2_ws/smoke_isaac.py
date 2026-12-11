from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.ros2.bridge');app.update()
import omni.usd
context=omni.usd.get_context()
context.open_stage('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc');app.update()
from isaacsim.core.api import SimulationContext
import time,json,rclpy
from sensor_msgs.msg import JointState
simulation=SimulationContext(physics_dt=1/60,rendering_dt=1/60,stage_units_in_meters=1.)
simulation.initialize_physics()
rclpy.init()
node=rclpy.create_node('isaac_ugv_smoke')
states=[]
sub=node.create_subscription(JointState,'/ugv/joint_states',lambda msg:states.append(msg),10)
pub=node.create_publisher(JointState,'/ugv/joint_command',10)
simulation.play()
print('SMOKE_PLAYING',flush=True)
start=time.monotonic();count=0
while time.monotonic()-start<45:
    simulation.step(render=False)
    rclpy.spin_once(node,timeout_sec=0)
    if count%6==0:
        msg=JointState();msg.name=['fl_steering'];msg.position=[.1];pub.publish(msg)
    if count%30==0:app.update()
    time.sleep(.005);count+=1
result={'messages':len(states),'steps':count}
if states:
    result['last']=dict(zip(states[-1].name,states[-1].position))
with open('C:/isaacsim/ros2_ws/smoke_result.json','w') as f:json.dump(result,f,indent=2)
print('SMOKE_RESULT',result,flush=True)
simulation.stop();node.destroy_node();rclpy.shutdown();app.close()
