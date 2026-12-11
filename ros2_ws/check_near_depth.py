"""Isolated headless sensor check. Does not start ROS relays or drive the UGV."""
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('omni.isaac.dynamic_control')
import omni.usd
from isaacsim.core.api import SimulationContext
from near_depth import NearDepth
from terrain_preview import TerrainPreview
from pathlib import Path
import json
import numpy as np
import time
from local_dwa import plan,assess
from pxr import UsdGeom,Gf

class NoDraw:
    def clear_lines(self): pass
    def draw_lines(self,*args): pass

try:
    context=omni.usd.get_context()
    context.open_stage('C:/isaacsim/assets/trees/forest_ugv_ros_fixed.usdc')
    app.update()
    stage=context.get_stage()
    for path in ['/World/UGV_ROS','/World/ZED_ROS','/Render']:
        if stage.GetPrimAtPath(path): stage.RemovePrim(path)
    sensors=NearDepth(stage)
    preview=TerrainPreview(stage,NoDraw())
    preview.report=Path('C:/isaacsim/ros2_ws/near_depth_check.json')
    sim=SimulationContext(physics_dt=1/60,rendering_dt=1/60,stage_units_in_meters=1.)
    sim.initialize_physics();sim.play()
    for i in range(100):
        sim.step(render=True)
    for label,enabled in [('all_sensors',True),('manual_light',False)]:
        sensors.set_enabled(enabled)
        for i in range(5):sim.step(render=True)
        start=time.perf_counter()
        for i in range(40):sim.step(render=True)
        print('PERF_FRAME_MS',label,(time.perf_counter()-start)*1000/40,flush=True)
    sensors.set_enabled(True)
    for i in range(3):sim.step(render=True)
    start=time.perf_counter()
    points,counts=sensors.read()
    print('PERF_READ_MS',(time.perf_counter()-start)*1000,flush=True)
    print('NEAR_COUNTS',counts,flush=True)
    start=time.perf_counter()
    print('NEAR_REPORT',preview.update(points,counts),flush=True)
    print('PERF_TERRAIN_MS',(time.perf_counter()-start)*1000,flush=True)
    report=json.loads(preview.report.read_text())
    p=np.asarray(report['points_local']);com=np.asarray(report['com_m'])
    envelopes=[dict(name=e['name'],low=np.asarray(e['low']),high=np.asarray(e['high'])) for e in report['envelopes']]
    print('NEAR_ASSESS',assess(p,[0.,0.,0.],com,0.,envelopes),flush=True)
    for x in [0.,.1,-.1]:
        for ox,oy in [[.265,.155],[.265,-.155],[-.265,.155],[-.265,-.155],[0.,0.],[.68,0.]]:
            patch=p[(abs(p[:,0]-x-ox)<.055)&(abs(p[:,1]-oy)<.055)]
            print('PATCH',x,ox,oy,len(patch),np.percentile(patch[:,2],[0,50,90,100]).tolist() if len(patch) else [],flush=True)
    origin=report['pose_world'];goal=[origin[0]+np.cos(origin[2]),origin[1]+np.sin(origin[2])]
    print('NEAR_PLAN',plan(report,goal),flush=True)
    assert assess(p,[0.,0.,0.],com,0.,envelopes)['state']=='green'
    assert plan(report,goal)['state']=='tracking'
    sensors.set_enabled(False)
    obstacle=UsdGeom.Cube.Define(stage,'/World/NearSensorTestObstacle')
    obstacle.CreateSizeAttr(1.)
    base_z=preview.dc.get_rigid_body_pose(preview.handle).p.z
    print('NEAR_BASE_Z',base_z,flush=True)
    center=Gf.Vec3d(origin[0]+.68*np.cos(origin[2]),origin[1]+.68*np.sin(origin[2]),base_z+.08)
    obstacle.AddTranslateOp().Set(center)
    obstacle.AddScaleOp().Set(Gf.Vec3f(.12,.25,.16))
    for i in range(3):sim.step(render=True)
    sensors.set_enabled(True)
    for i in range(4): sim.step(render=True)
    sensors.set_enabled(False)
    points,counts=sensors.read()
    preview.observations.clear()
    preview.update(points,counts)
    obstacle_report=json.loads(preview.report.read_text())
    result=assess(np.asarray(obstacle_report['points_local']),[0.,0.,0.],com,0.,envelopes)
    print('NEAR_REAL_OBSTACLE',result,flush=True)
    assert result['state']=='red', 'Rendered 16 cm obstacle must be detected'
    print('NEAR_TEST_PASS',flush=True)
    sensors.close();sim.stop()
except Exception:
    import traceback
    traceback.print_exc()
    print('NEAR_TEST_FAILED',flush=True)
finally:
    app.close()
