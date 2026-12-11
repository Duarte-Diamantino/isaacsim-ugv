import json,time
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
rclpy.init();n=rclpy.create_node('slam_validation');result={}
def odom(m):result['odom']={'frame':m.header.frame_id,'child':m.child_frame_id,'position':[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z]}
def cloud(m):result['map']={'frame':m.header.frame_id,'points':m.width*m.height,'bytes':len(m.data)}
subs=[n.create_subscription(Odometry,'/slam/odom',odom,10),n.create_subscription(PointCloud2,'/slam/cloud_map',cloud,10)]
end=time.monotonic()+35
while time.monotonic()<end and len(result)<2:rclpy.spin_once(n,timeout_sec=.1)
print(json.dumps(result));open('/mnt/c/isaacsim/ros2_ws/slam_validation.json','w').write(json.dumps(result,indent=2))
n.destroy_node();rclpy.shutdown()
assert result.get('map',{}).get('points',0)>0
assert 'odom' in result
