from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.ros2.bridge')
app.update()
import omni.usd
from pxr import UsdGeom, Gf
import sys
sys.path.insert(0, 'C:/isaacsim/ros2_ws')
from configure_isaac import configure
context = omni.usd.get_context()
context.open_stage('C:/isaacsim/assets/trees/forest_square_120m_water.usdc')
app.update()
stage = context.get_stage()
robot = UsdGeom.Xform.Define(stage, '/World/UGV')
robot.GetPrim().GetReferences().AddReference('C:/isaacsim/assets/ugv/ugv_a012.usd')
robot.ClearXformOpOrder()
robot.AddTranslateOp().Set(Gf.Vec3d(32, 0, -.25))
app.update()
configure()
out = 'C:/isaacsim/assets/trees/forest_ugv_ros.usdc'
stage.GetRootLayer().Export(out)
print('UGV_SCENE_SAVED', out, flush=True)
app.close()
