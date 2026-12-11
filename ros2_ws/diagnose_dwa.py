import json,numpy as np
from local_dwa import plan,assess
r=json.load(open('/mnt/c/isaacsim/ros2_ws/dwa_blocked_snapshot.json'))
p=np.array(r['points_local']);print('pose',r['pose_world'],'velocity',r['velocity_local'],'COM',r['com_m']);print('points bounds',p.min(0),p.max(0));print('envelopes',r['envelopes'])
e=[dict(name=v['name'],low=np.array(v['low']),high=np.array(v['high'])) for v in r['envelopes']]
for x in [0,.02,.1,.3,.6,1.,-.1]:
 print(x,assess(p,[x,0,0],np.array(r['com_m']),.06,e))
print('PLAN',plan(r,[35.8,2.2]))
