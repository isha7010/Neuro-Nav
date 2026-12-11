"""Reproducible baseline versus learned-readout simulation comparison."""
import argparse
import csv
from pathlib import Path
from neuronav.core import SCENARIOS, simulate

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--steps',type=int,default=750)
    parser.add_argument('--seed',type=int,default=7)
    parser.add_argument('--precision',choices=['FP32','INT8'],default='INT8')
    args=parser.parse_args()
    rows=[]
    for mode in ('baseline','trained'):
        for name in SCENARIOS:
            m=simulate(name,steps=args.steps,seed=args.seed,precision=args.precision,controller=mode)[-1]
            rows.append(m)
            print(f'{mode:8s} {name:20s} reached={m["reached_goal"]!s:5s} steps={m["steps"]:4d} blocked={m["blocked_motion_events"]:3d}')
    output=Path(__file__).resolve().parent/'controller_comparison.csv'
    with output.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    for mode in ('baseline','trained'):
        subset=[r for r in rows if r['controller']==mode]
        print(f'{mode}: {sum(r["reached_goal"] for r in subset)}/{len(subset)} reached, '
              f'{sum(r["blocked_motion_events"] for r in subset)} blocked motion events')
    print('Saved:',output)

if __name__=='__main__':main()
