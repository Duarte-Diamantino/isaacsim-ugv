from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('omni.isaac.dynamic_control')
import omni.usd
from pxr import UsdGeom,UsdPhysics,Sdf,Gf
context=omni.usd.get_context()
context.open_stage('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc');app.update()
stage=context.get_stage()
# Disable the ROS graph: tests exercise only water physics.
stage.GetPrimAtPath('/World/UGV_ROS').SetActive(False)
level=UsdGeom.BBoxCache(0,['default']).ComputeWorldBound(stage.GetPrimAtPath('/World/LakeWater')).ComputeAlignedRange().GetMidpoint()[2]
robot=UsdGeom.Xformable(stage.GetPrimAtPath('/World/UGV'))
robot.ClearXformOpOrder();robot.AddTranslateOp(opSuffix='waterTest').Set(Gf.Vec3d(0,4,level+.2))
paths=[]
for name,x,mass in [('Float',-1.,1.),('Sink',1.,16.)]:
    path='/World/WaterTest'+name;paths.append(path)
    cube=UsdGeom.Cube.Define(stage,path);cube.CreateSizeAttr(.2)
    cube.AddTranslateOp().Set(Gf.Vec3d(x,0,level+.35))
    UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim());UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(mass)
    cube.GetPrim().CreateAttribute('water:displacedVolume',Sdf.ValueTypeNames.Double).Set(.008)
from isaacsim.core.api import SimulationContext
from water_physics import LakePhysics,submerged_fraction,point_force
assert submerged_fraction(2,.1,0)==0
assert submerged_fraction(-2,.1,0)==1
assert abs(submerged_fraction(0,.1,0)-.5)<1e-9
assert abs(point_force(.001,1,[0,0,0],.01,.016,1)[2]-9.81)<1e-6
sim=SimulationContext(physics_dt=1/120,rendering_dt=1/60,stage_units_in_meters=1.)
sim.initialize_physics();water=LakePhysics(stage,extra_paths=paths)
sim.add_physics_callback('water_test',water.step);sim.play()
for i in range(1200):
    sim.step(render=False)
    if i%60==0:app.update()
positions={b['path']:water.dc.get_rigid_body_pose(b['handle']).p.z for b in water.bodies if b['path'] in paths}
print('WATER_TEST',positions,'surface',level,flush=True)
assert level-.12<positions[paths[0]]<level+.15,'Light cube did not float near surface'
assert positions[paths[1]]<level-.5,'Heavy cube did not sink'
base=next(b for b in water.bodies if b['path']=='/World/UGV/base')
robot_z=water.dc.get_rigid_body_pose(base['handle']).p.z
assert robot_z<level-.1,'Non-amphibious UGV did not submerge'
print('UGV submerged with articulated-body forces: base z=',robot_z,flush=True)
print('PASS: dry/submerged forces; 1kg cube floats; 16kg cube sinks',flush=True)
sim.stop();app.close()
