"""Add a chassis-mounted stereo camera and new crossbar; dimensions are provisional."""
exec(open('C:/isaacsim/assets/trees/make_sparse_forest.py').read().split('folder =')[0])
import shutil
from pathlib import Path
path=Path('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
backup=path.with_name('forest_ugv_ros_fixed.before_zed.usdc')
if not backup.exists(): shutil.copy2(path,backup)
stage=Usd.Stage.Open(str(path))
root='/World/UGV/base/ZED_Mount'
if stage.GetPrimAtPath(root): stage.RemovePrim(root)
UsdGeom.Xform.Define(stage,root)
def box(name,pos,size,color):
 p=UsdGeom.Cube.Define(stage,root+'/'+name)
 p.CreateSizeAttr(1)
 p.AddTranslateOp().Set(Gf.Vec3d(*pos))
 p.AddScaleOp().Set(Gf.Vec3f(*size))
 p.CreateDisplayColorAttr([Gf.Vec3f(*color)])
 return p
# All dimensions in chassis-local metres. Forward is -X.
for label,y in [('Left',.245),('Right',-.245)]:
 box('Post'+label,(-.68,y,.55),(.025,.025,.42),(.55,.57,.6))
box('NewCrossbar',(-.68,0,.7725),(.035,.54,.025),(.55,.57,.6))
box('CameraBracket',(-.68,0,.8025),(.04,.055,.035),(.15,.15,.17))
box('ZED_Housing',(-.70,0,.84),(.035,.175,.035),(.055,.06,.065))
for name,y in [('Left',.06),('Right',-.06)]:
 lens=UsdGeom.Cylinder.Define(stage,root+'/Lens'+name)
 lens.CreateAxisAttr('X');lens.CreateRadiusAttr(.012);lens.CreateHeightAttr(.009)
 lens.AddTranslateOp().Set(Gf.Vec3d(-.722,y,.84))
 lens.CreateDisplayColorAttr([Gf.Vec3f(.025,.06,.10)])
 cam=UsdGeom.Camera.Define(stage,root+'/Camera'+name)
 cam.AddTranslateOp().Set(Gf.Vec3d(-.728,y,.84))
 cam.AddRotateXYZOp().Set(Gf.Vec3f(90,0,90))
 cam.CreateClippingRangeAttr(Gf.Vec2f(.01,1000))
 cam.CreateFocalLengthAttr(2.8)
 cam.CreateHorizontalApertureAttr(4.8)
 cam.CreateVerticalApertureAttr(2.7)
 cam.GetPrim().SetDocumentation('Provisional stereo camera, 120 mm baseline. Not manufacturer-calibrated. No ROS image publisher configured.')
stage.GetPrimAtPath(root).SetDocumentation('New chassis-fixed crossbar with simplified ZED-style stereo camera. Provisional dimensions; visual mount inherits base rigid body, no extra articulation.')
stage.GetRootLayer().Save()
check=Usd.Stage.Open(str(path))
assert check.GetPrimAtPath(root+'/CameraLeft')
assert check.GetPrimAtPath('/World/UGV_ROS')
assert check.GetPrimAtPath('/World/UGV').HasAPI(UsdPhysics.ArticulationRootAPI)
m=UsdGeom.Xformable(check.GetPrimAtPath(root+'/CameraLeft')).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
assert (m.TransformDir(Gf.Vec3d(0,0,-1))-Gf.Vec3d(-1,0,0)).GetLength()<1e-6
print('Saved:',path,'\nBackup:',backup,'\nVerified stereo camera forward axis and preserved ROS graph/articulation.')
