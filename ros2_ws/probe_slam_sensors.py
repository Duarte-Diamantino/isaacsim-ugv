import time,json
import rclpy
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import QoSProfile, ReliabilityPolicy
qos_profile_sensor_data=QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE)
rclpy.init();n=rclpy.create_node('slam_sensor_probe');results={};subs=[]
for topic,typ in [('/zed/left/image_raw',Image),('/zed/depth/image_raw',Image),('/zed/left/camera_info',CameraInfo)]:
 def cb(m,t=topic):
  r=results.setdefault(t,{'count':0,'stamps':[]});r['count']+=1;r['stamps'].append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);r['encoding']=getattr(m,'encoding','info')
 subs.append(n.create_subscription(typ,topic,cb,qos_profile_sensor_data))
end=time.monotonic()+15
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
print(json.dumps(results));n.destroy_node();rclpy.shutdown()

