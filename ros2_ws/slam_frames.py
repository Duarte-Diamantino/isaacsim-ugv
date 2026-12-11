"""ROS frames and sensor-derived simulation clock; no simulator pose is used."""
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
rclpy.init();node=rclpy.create_node('zed_slam_frames')
broadcaster=StaticTransformBroadcaster(node)
transforms=[]
for child,y in [('zed_left_optical_frame',.06),('zed_right_optical_frame',-.06)]:
    t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=child
    t.transform.translation.x=.878;t.transform.translation.y=y;t.transform.translation.z=.49
    t.transform.rotation.x=-.5;t.transform.rotation.y=.5;t.transform.rotation.z=-.5;t.transform.rotation.w=.5
    transforms.append(t)
broadcaster.sendTransform(transforms)
publisher=node.create_publisher(Clock,'/clock',10)
def image(msg):
    clock=Clock();clock.clock=msg.header.stamp;publisher.publish(clock)
sub=node.create_subscription(CameraInfo,'/zed/left/camera_info',image,qos_profile_sensor_data)
try:rclpy.spin(node)
finally:node.destroy_node();rclpy.shutdown()


