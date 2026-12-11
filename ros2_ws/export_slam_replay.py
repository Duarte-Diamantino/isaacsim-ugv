from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import rosbag2_py as bag
from rclpy.serialization import serialize_message, deserialize_message
from sensor_msgs.msg import PointCloud2, PointField, CompressedImage
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

source, target = map(Path, sys.argv[1:])
stem = next(source.glob('*_camera_poses.txt')).name.removesuffix('_camera_poses.txt')
poses = np.loadtxt(source / (stem+'_camera_poses.txt'), ndmin=2)
storage = bag.StorageOptions(uri=str(target), storage_id='mcap')
converter = bag.ConverterOptions('', '')
writer = bag.SequentialWriter()
writer.open(storage, converter)
for topic, typ in [('/slam/cloud_map','sensor_msgs/msg/PointCloud2'),('/zed/image/compressed','sensor_msgs/msg/CompressedImage'),('/tf','tf2_msgs/msg/TFMessage')]:
    writer.create_topic(bag.TopicMetadata(id=0,name=topic,type=typ,serialization_format='cdr'))
fields = [PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','rgb'))]
parts=[]
for t,x,y,z,qx,qy,qz,qw,node in poses:
    node=str(int(node))
    timestamp=round(t*1e9)
    stamp=Time(sec=timestamp//10**9,nanosec=timestamp%10**9)
    image_path=source/(stem+'_rgb')/(node+'.jpg')
    rgb=cv2.imread(str(image_path))
    depth=cv2.imread(str(source/(stem+'_depth')/(node+'.png')),cv2.IMREAD_UNCHANGED)
    if depth.dtype==np.uint16:
        depth=depth.astype(np.float32)*.001
    elif depth.dtype==np.uint8 and depth.shape[-1]==4:
        depth=depth.view(np.float32).reshape(rgb.shape[:2])
    else:
        raise ValueError(f'Unsupported depth: {depth.shape} {depth.dtype}')
    assert depth.shape==rgb.shape[:2]
    yy,xx=np.mgrid[:depth.shape[0]:6,:depth.shape[1]:6]
    d=depth[yy,xx]
    valid=np.isfinite(d)&(d>.05)&(d<=20)
    yy,xx,d=yy[valid],xx[valid],d[valid]
    assert len(d)>0
    camera=cv2.FileStorage(str(source/(stem+'_calib')/(node+'.yaml')),cv2.FILE_STORAGE_READ)
    k=np.array([camera.getNode('camera_matrix').getNode('data').at(i).real() for i in range(9)]).reshape(3,3)
    camera.release()
    local=np.column_stack(((xx-k[0,2])*d/k[0,0],(yy-k[1,2])*d/k[1,1],d))
    xyz=Rotation.from_quat([qx,qy,qz,qw]).apply(local)+[x,y,z]
    b,g,r=rgb[yy,xx].astype(np.uint32).T
    color=((r<<16)|(g<<8)|b).view(np.float32)
    parts.append(np.column_stack((xyz,color)).astype('<f4'))
    points=np.concatenate(parts)
    cloud=PointCloud2(header=Header(stamp=stamp,frame_id='map'),height=1,width=len(points),fields=fields,point_step=16,row_step=16*len(points),is_dense=True)
    cloud.data=points.tobytes()
    tf=TransformStamped(header=Header(stamp=stamp,frame_id='map'),child_frame_id='zed_left_optical_frame')
    tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=map(float,(x,y,z))
    tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=map(float,(qx,qy,qz,qw))
    image=CompressedImage(header=Header(stamp=stamp,frame_id=tf.child_frame_id),format='jpeg',data=image_path.read_bytes())
    for topic,msg in [('/tf',TFMessage(transforms=[tf])),('/slam/cloud_map',cloud),('/zed/image/compressed',image)]:
        writer.write(topic,serialize_message(msg),timestamp)
del writer
reader=bag.SequentialReader()
reader.open(storage,converter)
clouds=[]
while reader.has_next():
    topic,data,t=reader.read_next()
    if topic=='/slam/cloud_map':
        clouds.append(deserialize_message(data,PointCloud2).width)
assert len(clouds)==len(poses) and clouds[-1]>0
print(len(clouds),'clouds;',clouds[-1],'points;',round(poses[-1,0]-poses[0,0],2),'seconds')

