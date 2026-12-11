from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
from isaacsim.core.utils.extensions import enable_extension
enable_extension('isaacsim.ros2.bridge');app.update()
import omni.usd,omni.timeline
from pxr import UsdGeom,Gf
s=omni.usd.get_context().get_stage()
root='/World/UGV/base/ZED_Mount/'
for name,y in [('CameraRight',-.06),('CameraLeft',.06)]:
 c=UsdGeom.Camera.Define(s,root+name);c.AddTranslateOp().Set(Gf.Vec3d(0,y,1));c.AddRotateXYZOp().Set(Gf.Vec3f(90,0,90))
 c.CreateFocalLengthAttr(2.8);c.CreateHorizontalApertureAttr(4.8);c.CreateVerticalApertureAttr(2.7)
b=UsdGeom.Cube.Define(s,'/World/Target');b.AddTranslateOp().Set(Gf.Vec3d(-3,0,1))
from zed_ros import configure_zed
products=configure_zed()
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
rclpy.init();n=rclpy.create_node('zed_smoke');received={};subs=[]
for topic,typ in [('/zed/left/image_raw',Image),('/zed/right/image_raw',Image),('/zed/depth/image_raw',Image),('/zed/points',PointCloud2),('/zed/left/camera_info',CameraInfo),('/zed/right/camera_info',CameraInfo)]:
 subs.append(n.create_subscription(typ,topic,lambda msg,t=topic:received.__setitem__(t,msg),qos_profile_sensor_data))
omni.timeline.get_timeline_interface().play()
for i in range(600):
 app.update();rclpy.spin_once(n,timeout_sec=.01)
 if len(received)==6:break
print('ZED_TEST', {k:(v.header.frame_id,len(v.data) if hasattr(v,'data') else list(v.p)) for k,v in received.items()},flush=True)
assert len(received)==6, list(received)
assert received['/zed/points'].width>0
n.destroy_node();rclpy.shutdown();app.close()

