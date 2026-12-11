from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'width':1024,'height':1024})
import omni.usd
import omni.replicator.core as rep
from pxr import UsdGeom,Gf
from PIL import Image
import numpy as np
import json
from pathlib import Path
out=Path('C:/isaacsim/ros2_ws/dashboard')
omni.usd.get_context().open_stage('C:/isaacsim/ros2_ws/dashboard/render_stage.usdc')
app.update()
s=omni.usd.get_context().get_stage()
p=s.GetPrimAtPath('/World/UGV_ROS')
if p:p.SetActive(False)
c=UsdGeom.Camera.Define(s,'/World/DashboardTop')
c.CreateProjectionAttr('orthographic')
c.CreateHorizontalApertureAttr(1200.)
c.CreateVerticalApertureAttr(1200.)
c.CreateClippingRangeAttr(Gf.Vec2f(.1,400.))
c.AddTranslateOp().Set(Gf.Vec3d(0,0,150))
product=rep.create.render_product(c.GetPath(),(2048,2048))
annotator=rep.AnnotatorRegistry.get_annotator('rgb')
annotator.attach([product])
import faulthandler
faulthandler.dump_traceback_later(45,repeat=True)
print('RENDER_START',flush=True)
for i in range(12):
    rep.orchestrator.step(rt_subframes=1,pause_timeline=True)
    app.update()
    print("RENDER_FRAME",i,flush=True)
data=annotator.get_data()
assert data.shape[:2]==(2048,2048),data.shape
assert np.std(data[:,:,:3])>5
Image.fromarray(data).save(out/'usd_top.png')
(out/'usd_top.json').write_text(json.dumps({'id':'usd_base','name':'Floresta USD · mapa base','image':'/usd_top.png','bounds':[-60,-60,60,60],'frame':'World','units':'m','north':'unreferenced','source':'forest_ugv_ros_fixed.usdc'}),encoding='utf-8')
print('TOP_MAP_SAVED',flush=True)
app.close()





