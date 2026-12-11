import numpy as np
from neuronav.core import SCENARIOS,scenario,Robot,sense,SpikeEncoder,LIFLayer,simulate

def test_scenarios():
    for name in SCENARIOS: assert scenario(name).name==name

def test_sensor():
    sc=scenario('Open Field');d=sense(Robot(),sc.obstacles)
    assert d.shape==(5,) and np.all(d>=0) and np.all(d<=30)

def test_spikes():
    s,r=SpikeEncoder().encode(np.array([1,5,10,20,30]),0,10)
    assert s.shape==(16,7) and r.shape==(7,)

def test_lif():
    c,o,v=LIFLayer(np.ones((4,7))).run(np.ones((16,7)))
    assert c.shape==(4,) and o.shape==(16,4)

def test_simulation():
    _,_,records,m=simulate('Open Field',steps=350)
    assert len(records)>0 and m['reached_goal'] and m['blocked_motion_events']==0
