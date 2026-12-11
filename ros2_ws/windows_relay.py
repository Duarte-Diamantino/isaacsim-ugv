"""Native Windows ROS <-> WSL ROS bridge over subprocess pipes, not network DDS."""
import os,sys,time,json,threading,queue,subprocess,glob
from state_io import write_snapshot
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.services.pip_archive-*/pip_prebundle'))
sys.path.extend(glob.glob('C:/isaacsim/extscache/omni.kit.pip_archive-*/pip_prebundle'))
base='C:/isaacsim/exts/isaacsim.ros2.bridge/jazzy'
sys.path.insert(0,base+'/rclpy');dll=os.add_dll_directory(base+'/lib')
import rclpy
from sensor_msgs.msg import JointState

child=subprocess.Popen(['wsl.exe','-d','Ubuntu-24.04','--','bash','-lc',
    'source /mnt/c/isaacsim/ros2_ws/activate.bash; exec python3 -u /mnt/c/isaacsim/ros2_ws/wsl_relay.py'],
    stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1,
    creationflags=subprocess.CREATE_NO_WINDOW)
incoming=queue.Queue()
def read_commands():
    for line in child.stdout:
        try:incoming.put(json.loads(line))
        except ValueError:print('WSL:',line.strip(),flush=True)
threading.Thread(target=read_commands,daemon=True).start()
rclpy.init();node=rclpy.create_node('ugv_windows_pipe_bridge')
publisher=node.create_publisher(JointState,'/ugv/joint_command',10)
counts={'states':0,'commands':0}
def states(msg):
    data={key:list(getattr(msg,key)) for key in ['name','position','velocity','effort']}
    data.update(sec=msg.header.stamp.sec,nanosec=msg.header.stamp.nanosec)
    try:child.stdin.write(json.dumps(data)+'\n');child.stdin.flush()
    except (BrokenPipeError,OSError):return
    counts['states']+=1
subscription=node.create_subscription(JointState,'/ugv/joint_states',states,10)
last=time.monotonic()
last_drive=0.
drive_names=['fl_wheel_drive','fr_wheel_drive','rl_wheel_drive','rr_wheel_drive']
def stop_drive():
    msg=JointState();msg.name=drive_names;msg.velocity=[0.]*4
    publisher.publish(msg)
print('Windows pipe bridge ready',flush=True)
try:
    while rclpy.ok() and child.poll() is None:
        rclpy.spin_once(node,timeout_sec=.01)
        for _ in range(100):
            try:data=incoming.get_nowait()
            except queue.Empty:break
            msg=JointState()
            for key in ['name','position','velocity','effort']:setattr(msg,key,data.get(key,[]))
            publisher.publish(msg);counts['commands']+=1
            if msg.velocity and any(n in drive_names for n in msg.name):
                last_drive=time.monotonic()
        if time.monotonic()-last_drive>.6:
            stop_drive()
        if time.monotonic()-last>5:
            write_snapshot('C:/isaacsim/ros2_ws/relay_status.json',counts)
            last=time.monotonic()
finally:
    stop_drive()
    child.stdin.close()
    try:child.wait(timeout=3)
    except subprocess.TimeoutExpired:child.terminate()
    node.destroy_node();rclpy.shutdown()
