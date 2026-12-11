import time
import unittest
import json
import tempfile
from pathlib import Path
from unittest.mock import patch
import numpy as np
from local_dwa import plan,rollout,joints
from autonomy_runtime import Autonomy


def report():
    x,y=np.meshgrid(np.arange(-2,3,.04),np.arange(-2,2,.04))
    points=np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
    return dict(points_local=points.tolist(),pose_world=[0.,0.,0.],velocity_local=[0.,0.],yaw_rate=0.,
                com_m=[.07,0.,.23],envelopes=[dict(name='antenna',low=[.66,-.19,.115],high=[.71,.19,.61])])


class DwaTests(unittest.TestCase):
    def test_forward(self):
        p=plan(report(),[2.,0.])
        self.assertEqual(p['state'],'tracking')
        self.assertGreater(p['speed'],0.)
        self.assertLessEqual(p['speed'],.09)

    def test_reverse(self):
        p=plan(report(),[-2.,0.])
        self.assertEqual(p['state'],'reverse')

    def test_unknown(self):
        r=report();r['points_local']=[]
        self.assertEqual(plan(r,[1.,0.])['state'],'blocked')

    def test_camera_blind_zone_explains_block(self):
        r=report()
        r['points_local']=[p for p in r['points_local'] if p[0]>1.9]
        p=plan(r,[2.,0.])
        self.assertEqual(p['blocker'],'near_field_unknown')
        self.assertGreater(p['nearest_observation_m'],1.9)
        a=Autonomy();a.result=p
        a.try_recovery(r)
        self.assertEqual(a.result['blocker'],'near_field_unknown')

    def test_antenna_and_drop(self):
        r=report();p=np.array(r['points_local']);com=np.array(r['com_m'])
        env=[dict(name='antenna',low=np.array([.66,-.19,.115]),high=np.array([.71,.19,.61]))]
        p[(p[:,0]>.70)&(p[:,0]<.86),2]=.19
        self.assertIsNone(rollout(p,com,env,'1',.06,0.))
        p=np.array(r['points_local']);p=p[~((p[:,0]>.3)&(p[:,0]<.5))]
        self.assertIsNone(rollout(p,com,env,'1',.12,0.))

    def test_sideways_and_pivot(self):
        r=report();p=plan(r,[0.,2.])
        self.assertIn(p.get('mode'),('2','3','4'))
        angles,speeds=joints('3',.1,np.pi/2)
        self.assertTrue(all(a==np.pi/2 for a in angles))
        self.assertEqual(speeds[0],-speeds[1])

    def test_arrival_and_cancel(self):
        self.assertEqual(plan(report(),[.1,0.])['state'],'arrived')
        a=Autonomy();a.enabled=True;a.goal=[1,0];a.cancel()
        self.assertIsNone(a.goal);self.assertIsNone(a.step({},0))

    def test_stale_inputs_stop(self):
        r=report();r.update(timestamp=time.time()-4,speed_mps=0.)
        with tempfile.TemporaryDirectory() as folder,patch('autonomy_runtime.ROOT',Path(folder)):
            file=Path(folder)/'terrain_preview.json';file.write_text(json.dumps(r))
            a=Autonomy();a.enabled=True;a.goal=[2.,0.]
            self.assertEqual(a.step({},0)[1],[0.]*4)
            self.assertEqual(a.result['state'],'blocked')
            r['timestamp']=time.time();file.write_text(json.dumps(r))
            self.assertEqual(a.step({},2.)[1],[0.]*4)

    def test_steering_before_propulsion(self):
        r=report();r.update(timestamp=time.time(),speed_mps=0.)
        with tempfile.TemporaryDirectory() as folder,patch('autonomy_runtime.ROOT',Path(folder)):
            (Path(folder)/'terrain_preview.json').write_text(json.dumps(r))
            a=Autonomy();a.enabled=True;a.goal=[0.,2.]
            angles,drive=a.step({},0.)
            self.assertEqual(drive,[0.]*4)
            self.assertIn(a.result['phase'],('alinhar rodas','travar para mudar direcao'))
            positions=dict(zip(['fl_steering','fr_steering','rl_steering','rr_steering'],angles))
            _,drive=a.step(positions,0.)
            self.assertTrue(any(drive))


if __name__=='__main__':
    unittest.main()
