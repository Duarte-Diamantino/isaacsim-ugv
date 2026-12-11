"""Receive serialized ROS sensor messages from Windows, preserving headers."""
import sys,json,base64
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
rclpy.init();node=rclpy.create_node('zed_wsl_pipe_bridge')
types={'/zed/left/image_raw':Image,'/zed/right/image_raw':Image,'/zed/depth/image_raw':Image,'/zed/points':PointCloud2,'/zed/left/camera_info':CameraInfo,'/zed/right/camera_info':CameraInfo}
sensor_qos=QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
pubs={topic:node.create_publisher(typ,topic,sensor_qos) for topic,typ in types.items()}
try:
    for line in sys.stdin:
        packet=json.loads(line);topic=packet['topic']
        pubs[topic].publish(deserialize_message(base64.b64decode(packet['cdr']),types[topic]))
        rclpy.spin_once(node,timeout_sec=0)
finally:
    node.destroy_node();rclpy.shutdown()

