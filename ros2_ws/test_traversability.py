import sys
sys.path.insert(0,'C:/isaacsim/exts/omni.pip.compute/pip_prebundle')
sys.path.insert(0,'C:/isaacsim/ros2_ws')
import numpy as np
from traversability import evaluate
x,y=np.meshgrid(np.arange(0,4,.01),np.arange(-.6,.6,.01))
flat=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
com=np.array([.07,0,.23])
assert evaluate(flat,1.,com)['state']=='green'
assert evaluate(flat,1.,com,1.)['state']=='yellow'
assert evaluate(flat[:0],1.,com)['state']=='unknown'
slope=flat.copy();slope[:,2]=slope[:,1]
assert evaluate(slope,1.,com)['state']=='red'
rock=flat.copy();rock[(abs(rock[:,0]-1)<.1)&(abs(rock[:,1])<.1),2]=.1
assert evaluate(rock,1.,com)['state']=='red'
gap=flat[~((abs(flat[:,0]-1.265)<.08)&(abs(flat[:,1]-.155)<.08))]
assert evaluate(gap,1.,com)['state']=='unknown'
print('PASS flat, speed, empty, cross-slope, belly obstacle, missing wheel support')
envelope={'name':'gpr_rx_antenna','low':np.array([.66,-.19,.115]),'high':np.array([.71,.19,.61])}
assert evaluate(flat,1.,com,envelopes=[envelope])['state']=='green'
antenna_obstacle=flat.copy()
antenna_obstacle[(abs(antenna_obstacle[:,0]-1.68)<.04)&(abs(antenna_obstacle[:,1])<.2),2]=.19
assert evaluate(antenna_obstacle,1.,com,envelopes=[envelope])['state']=='red'
assert evaluate(antenna_obstacle,1.,com)['state']=='green'
envelope['low'][2]=.35
assert evaluate(antenna_obstacle,1.,com,envelopes=[envelope])['state']=='green'
assert evaluate(flat,-1.,com,envelopes=[envelope])['state']=='unknown'
print('PASS antenna collision, raised antenna, reverse unseen terrain')
