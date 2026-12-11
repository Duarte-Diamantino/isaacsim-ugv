"""Runtime ROS stereo publishers for the chassis-mounted simulated ZED."""
def configure_zed():
    import omni.graph.core as og
    import omni.replicator.core as rep
    root='/World/UGV/base/ZED_Mount/'
    # Optical +X points along chassis +Y: left optical centre is at -Y.
    products=[rep.create.render_product(root+name,(640,360)) for name in ('CameraRight','CameraLeft')]
    k=og.Controller.Keys
    nodes=[('Tick','omni.graph.action.OnPlaybackTick'),('Context','isaacsim.ros2.bridge.ROS2Context')]
    connections=[];values=[]
    for name,kind,topic,index in [('Left','rgb','/zed/left/image_raw',0),('Right','rgb','/zed/right/image_raw',1),('Depth','depth','/zed/depth/image_raw',0),('Points','depth_pcl','/zed/points',0)]:
        nodes.append((name,'isaacsim.ros2.bridge.ROS2CameraHelper'))
        connections.append(('Tick.outputs:tick',name+'.inputs:execIn'))
        for key,value in dict(type=kind,topicName=topic,frameId='zed_'+('right' if index else 'left')+'_optical_frame',renderProductPath=products[index].path,frameSkipCount=5,queueSize=1).items():
            values.append((name+'.inputs:'+key,value))
    nodes.append(('Info','isaacsim.ros2.bridge.ROS2CameraInfoHelper'))
    connections.append(('Tick.outputs:tick','Info.inputs:execIn'))
    for key,value in dict(renderProductPath=products[0].path,renderProductPathRight=products[1].path,topicName='/zed/left/camera_info',topicNameRight='/zed/right/camera_info',frameId='zed_left_optical_frame',frameIdRight='zed_right_optical_frame',frameSkipCount=5,queueSize=1).items():
        values.append(('Info.inputs:'+key,value))
    connections += [('Context.outputs:context',name+'.inputs:context') for name in ['Left','Right','Depth','Points','Info']]
    og.Controller.edit({'graph_path':'/World/ZED_ROS','evaluator_name':'execution'}, {k.CREATE_NODES:nodes,k.CONNECT:connections,k.SET_VALUES:values})
    return products

