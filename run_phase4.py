from pathlib import Path
import sys,csv
from neuronav.core import simulate,SCENARIOS
root=Path(__file__).resolve().parent
rows=[]
for name in SCENARIOS:
    try:
        _,_,_,m=simulate(name,steps=750,dt=.16,precision='INT8',controller='sensor_planner',model_path=str(root/'models'/'navigation_readout_int8.npz'))
        rows.append(m)
        print(f'{name:22s} success={m["reached_goal"]} steps={m["steps"]} blocked={m["blocked_motion_events"]}')
    except Exception as e:
        print(f'{name}: ERROR {e}')
        raise
with (root/'phase4_sensor_results.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
print('Success:',sum(x['reached_goal'] for x in rows),'/',len(rows))
