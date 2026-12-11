from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.ros2.bridge');app.update()
import omni.usd,omni.timeline,carb,time,json
try:
    import omni.physxsupportui.bindings._physxSupportUi as support
    carb.settings.get_settings().set_bool(support.SETTINGS_PHYSICS_INSPECTOR_ENABLED,False)
except ModuleNotFoundError:
    pass
omni.usd.get_context().open_stage('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc');app.update()
timeline=omni.timeline.get_timeline_interface()
timeline.set_end_time(86400);timeline.set_looping(False)
from isaacsim.core.api import SimulationContext
simulation=SimulationContext(physics_dt=1/60,rendering_dt=1/60,stage_units_in_meters=1.)
simulation.initialize_physics()
import rclpy
from sensor_msgs.msg import JointState
rclpy.init();node=rclpy.create_node('play_stop_check');messages=[]
sub=node.create_subscription(JointState,'/ugv/joint_states',lambda m:messages.append(m),10)
results=[]
for cycle in range(2):
    before=len(messages);simulation.play();deadline=time.monotonic()+25
    if cycle:simulation.reset()
    while time.monotonic()<deadline:
        simulation.step(render=True);rclpy.spin_once(node,timeout_sec=0)
    results.append(len(messages)-before)
    simulation.stop()
    for i in range(8):app.update()
    print('PLAY_STOP_CYCLE',cycle,results[-1],flush=True)
with open('C:/isaacsim/ros2_ws/play_stop_result.json','w') as f:json.dump(results,f)
node.destroy_node();rclpy.shutdown();app.close()
