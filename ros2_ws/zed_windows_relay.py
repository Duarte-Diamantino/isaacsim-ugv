"""Separate bounded sensor pipe: image traffic cannot block joint commands."""
import os,sys,glob,subprocess,threading,json,base64,time
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.services.pip_archive-*/pip_prebundle'))
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle'))
base='C:/isaacsim/exts/isaacsim.ros2.bridge/jazzy'
sys.path.insert(0,base+'/rclpy');dll=os.add_dll_directory(base+'/lib')
import rclpy
from rclpy.serialization import serialize_message
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
child=subprocess.Popen(['wsl.exe','-d','Ubuntu-24.04','--','bash','-lc','source /mnt/c/isaacsim/ros2_ws/activate.bash; exec python3 -u /mnt/c/isaacsim/ros2_ws/zed_wsl_relay.py'],stdin=subprocess.PIPE,creationflags=subprocess.CREATE_NO_WINDOW)
pending={};condition=threading.Condition();running=True
counts={}
def send():
    while running:
        with condition:
            condition.wait_for(lambda: pending or not running)
            batch=list(pending.items());pending.clear()
        for topic,payload in batch:
            try:
                child.stdin.write((json.dumps({'topic':topic,'cdr':base64.b64encode(payload).decode('ascii')})+'\n').encode());child.stdin.flush()
                counts[topic]=counts.get(topic,0)+1
            except (BrokenPipeError,OSError): return
threading.Thread(target=send,daemon=True).start()
rclpy.init();node=rclpy.create_node('zed_windows_pipe_bridge')
subs=[]
for topic,typ in [('/zed/left/image_raw',Image),('/zed/right/image_raw',Image),('/zed/depth/image_raw',Image),('/zed/points',PointCloud2),('/zed/left/camera_info',CameraInfo),('/zed/right/camera_info',CameraInfo)]:
    def callback(msg,topic=topic):
        with condition:
            pending[topic]=serialize_message(msg);condition.notify()
    subs.append(node.create_subscription(typ,topic,callback,qos_profile_sensor_data))
last=time.monotonic()
try:
    while rclpy.ok() and child.poll() is None:
        rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()-last>5:
            with open('C:/isaacsim/ros2_ws/zed_relay_status.json','w') as f:json.dump(counts,f)
            last=time.monotonic()
finally:
    running=False
    with condition:condition.notify_all()
    child.terminate();node.destroy_node();rclpy.shutdown()
