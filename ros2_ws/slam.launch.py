"""RGB-D visual SLAM; all poses come from visual odometry, never Isaac ground truth."""
from datetime import datetime
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    folder=Path('/mnt/c/isaacsim/ros2_ws/slam_maps');folder.mkdir(exist_ok=True)
    database=str(folder/('forest_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.db'))
    shared={'use_sim_time':True,'frame_id':'base_link','approx_sync':True,
            'approx_sync_max_interval':.04,'topic_queue_size':30,'sync_queue_size':30,
            'qos':1,'qos_camera_info':1,'wait_for_transform':.2}
    remaps=[('rgb/image','/zed/left/image_raw'),('depth/image','/zed/depth/image_raw'),
            ('rgb/camera_info','/zed/left/camera_info'),('odom','/slam/odom')]
    return LaunchDescription([
        ExecuteProcess(cmd=['python3','/mnt/c/isaacsim/ros2_ws/slam_frames.py'],output='screen'),
        Node(package='rtabmap_odom',executable='rgbd_odometry',name='visual_odometry',namespace='slam',
             output='screen',parameters=[shared,{'odom_frame_id':'odom','publish_tf':True,
                 'Odom/ResetCountdown':'0','Vis/MinInliers':'15','Vis/MaxDepth':'20.0'}],remappings=remaps),
        Node(package='rtabmap_slam',executable='rtabmap',name='rtabmap',namespace='slam',
             output='screen',parameters=[shared,{'database_path':database,'subscribe_depth':True,
                 'subscribe_rgb':True,'subscribe_odom_info':False,'map_frame_id':'map',
                 'publish_tf':True,'Rtabmap/DetectionRate':'1.0','Grid/RangeMax':'20.0',
                 'Grid/CellSize':'0.1','Grid/3D':'true','RGBD/LinearUpdate':'0.05',
                 'RGBD/AngularUpdate':'0.05'}],remappings=remaps),
    ])
