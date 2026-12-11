"""Interactive UGV simulation with explicit physics lifecycle and ROS graph."""
from isaacsim import SimulationApp
app=SimulationApp({'headless':False})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.ros2.bridge')
enable_extension('omni.isaac.dynamic_control')
enable_extension('isaacsim.util.debug_draw')
app.update()
import omni.usd,omni.timeline
import os
context=omni.usd.get_context()
context.open_stage(os.environ.get('UGV_SCENE', 'C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc'))
app.update()
import carb
# Fixed exposure avoids adaptation when near cameras are enabled in bursts.
carb.settings.get_settings().set_bool('/rtx/post/histogram/enabled',False)
from isaacsim.core.api import SimulationContext
from zed_ros import configure_zed
zed_products = configure_zed()
from zed_overlay import ZedPointOverlay
zed_overlay = ZedPointOverlay(zed_products[0])
from omni.kit.viewport.utility import get_active_viewport
timeline=omni.timeline.get_timeline_interface()
timeline.set_end_time(86400.0);timeline.set_looping(False)
viewport=get_active_viewport()
from follow_camera import create_follow_camera
follow_camera_path = create_follow_camera(context.get_stage())
if viewport:viewport.set_active_camera(follow_camera_path)
simulation=SimulationContext(physics_dt=1/60,rendering_dt=1/60,stage_units_in_meters=1.)
simulation.initialize_physics()
from water_physics import LakePhysics
water=LakePhysics(context.get_stage())
simulation.add_physics_callback('lake_water',water.step)
simulation.play()
import subprocess
relay_log=open('C:/isaacsim/ros2_ws/relay.log','a')
relay=subprocess.Popen(['C:/isaacsim/kit/python/python.exe','-u','C:/isaacsim/ros2_ws/windows_relay.py'],
    stdout=relay_log,stderr=relay_log,creationflags=subprocess.CREATE_NO_WINDOW)
print('UGV: physics initialized; ROS joint states active. Simulation started.',flush=True)
zed_log=open('C:/isaacsim/ros2_ws/zed_relay.log','a')
zed_relay=subprocess.Popen(['C:/isaacsim/kit/python/python.exe','-u','C:/isaacsim/ros2_ws/zed_windows_relay.py'],
    stdout=zed_log,stderr=zed_log,creationflags=subprocess.CREATE_NO_WINDOW)
needs_reset=False
try:
    while app.is_running():
        if simulation.is_playing():
            if needs_reset:
                simulation.reset()
                water.reset()
                needs_reset=False
            zed_overlay.before_render()
            simulation.step(render=True)
            zed_overlay.update()
        else:
            if simulation.is_stopped():
                needs_reset=True
                zed_overlay.clear()
            app.update()
finally:
    # A cleanup error must not skip relay termination or Kit's normal shutdown.
    import traceback
    for cleanup in (zed_overlay.close,zed_relay.terminate,zed_log.close,
                    relay.terminate,relay_log.close,simulation.stop,app.close):
        try:
            cleanup()
        except Exception:
            traceback.print_exc()
