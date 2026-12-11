"""Reproducible deterministic comparison; run from the project root."""
from pathlib import Path
import csv
from neuronav.core import SCENARIOS, simulate

root=Path(__file__).resolve().parent
model=root/'models'/'navigation_readout_int8.npz'
if not model.exists():
    raise FileNotFoundError(f'Missing model: {model}')
rows=[]
for controller in ('baseline','trained','hybrid','memory_hybrid','planner_hybrid'):
    for name in SCENARIOS:
        _,_,_,m=simulate(name,steps=750,dt=.16,precision='INT8',seed=7,
                          controller=controller,model_path=str(model))
        rows.append(m)
        print(f'{controller:15} {name:20} success={m["reached_goal"]} steps={m["steps"]} distance={m["goal_distance"]:.2f}')
with (root/'phase32_results.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print('\nSummary:')
for c in ('baseline','trained','hybrid','memory_hybrid','planner_hybrid'):
    subset=[r for r in rows if r['controller']==c]
    print(c,sum(r['reached_goal'] for r in subset),'/',len(subset))
print('Saved phase32_results.csv')
