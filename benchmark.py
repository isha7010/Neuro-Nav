import csv, argparse
from neuronav.core import SCENARIOS,simulate
p=argparse.ArgumentParser();p.add_argument('--steps',type=int,default=500);p.add_argument('--precision',choices=['FP32','INT8'],default='FP32');a=p.parse_args()
rows=[]
for name in SCENARIOS:
    _,_,_,metrics=simulate(name,steps=a.steps,precision=a.precision)
    rows.append(metrics)
    print(f"{name:22} goal={metrics['reached_goal']} blocked={metrics['blocked_motion_events']} distance={metrics['goal_distance']:.2f}")
with open('benchmark_results.csv','w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
print('Saved benchmark_results.csv')
