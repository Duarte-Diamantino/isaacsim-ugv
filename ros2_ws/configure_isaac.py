"""Run in Isaac Sim Script Editor after opening the supplied UGV scene."""
import omni.graph.core as og
import omni.usd
from pxr import UsdPhysics

def configure(robot_path='/World/UGV'):
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(robot_path)
    if not prim or not prim.HasAPI(UsdPhysics.ArticulationRootAPI):
        raise RuntimeError(f'Articulation root missing: {robot_path}')
    graph = '/World/UGV_ROS'
    if stage.GetPrimAtPath(graph):
        raise RuntimeError('UGV_ROS already exists; configuration was not duplicated.')
    keys = og.Controller.Keys
    og.Controller.edit({'graph_path': graph, 'evaluator_name': 'execution'}, {
        keys.CREATE_NODES: [
            ('Tick', 'omni.graph.action.OnPlaybackTick'),
            ('Time', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
            ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
            ('Publish', 'isaacsim.ros2.bridge.ROS2PublishJointState'),
            ('Subscribe', 'isaacsim.ros2.bridge.ROS2SubscribeJointState'),
            ('Controller', 'isaacsim.core.nodes.IsaacArticulationController'),
            ('Clock', 'isaacsim.ros2.bridge.ROS2PublishClock')],
        keys.CONNECT: [
            ('Tick.outputs:tick', f'{n}.inputs:execIn') for n in ['Publish','Subscribe','Controller','Clock']
        ] + [('Context.outputs:context', f'{n}.inputs:context') for n in ['Publish','Subscribe','Clock']]
          + [('Time.outputs:simulationTime', f'{n}.inputs:timeStamp') for n in ['Publish','Clock']]
          + [(f'Subscribe.outputs:{name}', f'Controller.inputs:{name}')
             for name in ['jointNames','positionCommand','velocityCommand','effortCommand']],
        keys.SET_VALUES: [
            ('Context.inputs:domain_id', 0),
            ('Publish.inputs:targetPrim', [robot_path]),
            ('Publish.inputs:topicName', '/ugv/joint_states'),
            ('Subscribe.inputs:topicName', '/ugv/joint_command'),
            ('Controller.inputs:robotPath', robot_path),
            ('Clock.inputs:topicName', '/clock')]})
    print('UGV ROS graph configured. Press Play to connect.')

if __name__ == '__main__':
    configure()
