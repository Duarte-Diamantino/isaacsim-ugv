import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from mission import validate_waypoints
from autonomy_runtime import Autonomy
from local_dwa import plan
from test_local_dwa import report


class MissionTests(unittest.TestCase):
    def test_validation(self):
        self.assertAlmostEqual(validate_waypoints([dict(x=1,y=2,heading_deg=90)])[0][2],math.pi/2)
        for points in ([],[dict(x=61,y=0,heading_deg=0)],[dict(x=0,y=0,heading_deg=float('nan'))]):
            with self.assertRaises(ValueError): validate_waypoints(points)

    def test_heading_before_arrival(self):
        r=report()
        result=plan(r,[0.,0.,math.pi/2])
        self.assertEqual(result['mode'],'4')
        self.assertEqual(result['state'],'tracking')
        self.assertEqual(plan(r,[0.,0.,.01])['state'],'arrived')
        r['yaw_rate']=.2
        self.assertEqual(plan(r,[0.,0.,.01])['state'],'braking')

    def test_sequence_completion_cancel(self):
        with tempfile.TemporaryDirectory() as folder,patch('autonomy_runtime.ROOT',Path(folder)):
            r=report();r.update(timestamp=time.time(),speed_mps=0.)
            (Path(folder)/'terrain_preview.json').write_text(json.dumps(r))
            a=Autonomy();a.start_mission([dict(x=1,y=0,heading_deg=90),dict(x=2,y=0,heading_deg=-90)])
            with patch('autonomy_runtime.plan',return_value=dict(state='arrived',reason='ok',speed=0.)):
                self.assertEqual(a.step({},0)[1],[0.]*4)
                self.assertEqual(a.waypoint_index,1)
                self.assertEqual(a.goal,[2,0,-math.pi/2])
                a.last_plan=0
                a.step({},0)
                self.assertEqual(a.result['state'],'completed')
                self.assertFalse(a.enabled)
            a.cancel();self.assertEqual(a.waypoints,[])
