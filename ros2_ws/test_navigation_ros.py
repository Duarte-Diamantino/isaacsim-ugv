"""ROS wiring smoke test: run with ROS_DOMAIN_ID=117, never the vehicle domain."""
import os
import tempfile
import time
from pathlib import Path
from unittest.mock import patch
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from forest_ugv_control.keyboard_controller import KeyboardController

assert os.environ.get('ROS_DOMAIN_ID')=='117', 'Use the isolated test domain 117'
rclpy.init()
node=None
try:
    with tempfile.TemporaryDirectory() as folder,patch('fcntl.flock'),patch('autonomy_runtime.ROOT',Path(folder)):
        node=KeyboardController()
        node.nav_root=Path(folder)
        assert not node.autonomy.enabled
        goal=PoseStamped();goal.header.frame_id='map';goal.pose.position.x=1.
        node.goal(goal);assert node.autonomy.goal is None
        goal.header.frame_id='World';node.goal(goal)
        assert node.autonomy.goal==[1.,0.]
        assert not node.autonomy.enabled
        node.control_mode(String(data='auto'))
        node.publish()
        assert node.autonomy.result['state']=='blocked'
        node.on_key(String(data=' '))
        assert not node.autonomy.enabled and node.autonomy.goal is None
        node.publish()
        assert (Path(folder)/'navigation_status.json').is_file()
        print('PASS ROS init, World goal validation, explicit arming, missing terrain stop, keyboard override')
finally:
    if node is not None:
        node.destroy_node()
    rclpy.shutdown()
