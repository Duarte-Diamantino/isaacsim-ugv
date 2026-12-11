"""ROS on WSL side. Stdout is exclusively newline-delimited JSON."""
import json,sys,threading,queue,time
import rclpy
from sensor_msgs.msg import JointState

incoming=queue.Queue()
def read_pipe():
    for line in sys.stdin:
        try:incoming.put(json.loads(line))
        except ValueError:pass
    incoming.put(None)
threading.Thread(target=read_pipe,daemon=True).start()
rclpy.init();node=rclpy.create_node('ugv_wsl_pipe_bridge')
publisher=node.create_publisher(JointState,'/ugv/joint_states',10)
def command(msg):
    data={key:list(getattr(msg,key)) for key in ['name','position','velocity','effort']}
    print(json.dumps(data),flush=True)
subscription=node.create_subscription(JointState,'/ugv/joint_command',command,10)
print('WSL pipe bridge ready',file=sys.stderr,flush=True)
running=True
count=0
try:
    while running and rclpy.ok():
        rclpy.spin_once(node,timeout_sec=.01)
        for _ in range(100):
            try:data=incoming.get_nowait()
            except queue.Empty:break
            if data is None:running=False;break
            msg=JointState()
            for key in ['name','position','velocity','effort']:setattr(msg,key,data.get(key,[]))
            msg.header.stamp.sec=data.get('sec',0);msg.header.stamp.nanosec=data.get('nanosec',0)
            publisher.publish(msg)
            count+=1
            if count%100==0:
                with open('/mnt/c/isaacsim/ros2_ws/wsl_relay_status.json','w') as f:json.dump({'states_published':count},f)
finally:
    node.destroy_node();rclpy.shutdown()
