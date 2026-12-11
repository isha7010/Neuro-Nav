from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Optional
import math, random, copy, os
import numpy as np

W, H = 120.0, 72.0
MAX_RANGE = 30.0
SENSOR_ANGLES = np.deg2rad([55, 28, 0, -28, -55])
SENSOR_NAMES = ["LF", "L", "C", "R", "RF"]

@dataclass
class Obstacle:
    x: float; y: float; r: float = 2.5
    kind: str = "rock"; vx: float = 0.0; vy: float = 0.0
    w: float = 0.0; h: float = 0.0
    active: bool = True

    def step(self, dt: float):
        if not self.active: return
        self.x += self.vx * dt; self.y += self.vy * dt
        if self.kind in {"vehicle", "drone"}:
            if self.x < 5 or self.x > W-5: self.vx *= -1
            if self.y < 5 or self.y > H-5: self.vy *= -1
            self.x = float(np.clip(self.x, 5, W-5)); self.y = float(np.clip(self.y, 5, H-5))

@dataclass
class Goal:
    x: float; y: float; radius: float = 3.0

@dataclass
class Robot:
    x: float = 7.0; y: float = H/2; angle: float = 0.0
    speed: float = 3.2; turn_rate: float = 1.55; radius: float = 2.2
    vehicle: str = "rover"

    def pose(self): return np.array([self.x, self.y, self.angle], dtype=float)

@dataclass
class Scenario:
    name: str
    obstacles: List[Obstacle]
    goal: Goal
    description: str
    start: Tuple[float,float,float] = (7.0, H/2, 0.0)

SCENARIOS = [
    "Open Field", "Obstacle Ahead", "Left Blockage", "Right Blockage", "Slalom Rocks",
    "Narrow Corridor", "Dead End", "Moving Vehicles", "Cross Traffic", "Forest Trail",
    "Warehouse Aisles", "Cluttered Yard", "Dynamic Maze", "Twin Gates"
]

def scenario(name: str, seed: int = 7) -> Scenario:
    rng = np.random.default_rng(seed)
    obs=[]; gy=H/2
    if name == "Open Field": pass
    elif name == "Obstacle Ahead": obs=[Obstacle(56,36,7,"rock"), Obstacle(77,49,4,"rock")]
    elif name == "Left Blockage": obs=[Obstacle(52,49,8,"rock"), Obstacle(75,25,5,"rock")]
    elif name == "Right Blockage": obs=[Obstacle(52,23,8,"rock"), Obstacle(76,47,5,"rock")]
    elif name == "Slalom Rocks":
        for i,x in enumerate(np.linspace(30,100,8)):
            obs.append(Obstacle(x, 24 if i%2 else 48, 4.2+(i%3)*.5, "rock"))
    elif name == "Narrow Corridor":
        for x in np.linspace(28,98,8):
            obs += [Obstacle(x,16,4,"wall",w=6,h=4), Obstacle(x+2,56,4,"wall",w=6,h=4)]
    elif name == "Dead End":
        obs += [Obstacle(72,36,9,"wall",w=8,h=8), Obstacle(72,21,5,"rock"), Obstacle(72,51,5,"rock")]
    elif name == "Moving Vehicles":
        for i,y in enumerate([23,36,49]): obs.append(Obstacle(65+i*10,y,2.6,"vehicle",vx=(-1 if i%2 else 1)*2.5,vy=0))
    elif name == "Cross Traffic":
        for i,x in enumerate([55,80]): obs.append(Obstacle(x,36,2.6,"vehicle",vx=0,vy=(2.8 if i==0 else -2.2)))
        obs += [Obstacle(66,22,4,"rock"),Obstacle(92,50,4,"rock")]
    elif name == "Forest Trail":
        for x in np.linspace(25,105,9):
            cy=36 + (9 if int(x)%2 else -9)
            obs += [Obstacle(x,cy-14,2.8,"tree"),Obstacle(x+2,cy+14,2.8,"tree")]
    elif name == "Warehouse Aisles":
        for x in [32,52,72,92]: obs.append(Obstacle(x,36,2,"wall",w=4,h=28))
        for y in [20,52]: obs.append(Obstacle(62,y,2,"wall",w=24,h=4))
    elif name == "Cluttered Yard":
        for i in range(14):
            x=float(rng.uniform(30,108)); y=float(rng.uniform(8,64)); r=float(rng.uniform(2,4.2))
            if abs(y-36)<8: y += 10 if y<36 else -10
            obs.append(Obstacle(x,y,r,"crate" if i%3==0 else "rock"))
    elif name == "Dynamic Maze":
        for x in [35,55,75,95]:
            gap=18 if int(x/20)%2 else 54
            obs.append(Obstacle(x,28,2,"wall",w=5,h=32)); obs.append(Obstacle(x,gap,2,"gate",w=5,h=9))
        obs += [Obstacle(60,14,2.5,"vehicle",vx=1.5,vy=0),Obstacle(87,58,2.5,"vehicle",vx=-1.3,vy=0)]
    elif name == "Twin Gates":
        obs += [Obstacle(52,19,2,"wall",w=5,h=22),Obstacle(52,53,2,"wall",w=5,h=22),
                Obstacle(82,30,2,"wall",w=5,h=22),Obstacle(82,66,2,"wall",w=5,h=22)]
    else: raise ValueError(name)
    return Scenario(name,obs,Goal(W-7,gy,5.0),f"Procedural {name.lower()} environment.")

def ray_circle(px,py,dx,dy,o:Obstacle):
    ox,oy=px-o.x,py-o.y; b=2*(dx*ox+dy*oy); c=ox*ox+oy*oy-o.r*o.r; disc=b*b-4*c
    if disc<0:return None
    s=math.sqrt(disc); vals=[(-b-s)/2,(-b+s)/2]; vals=[t for t in vals if t>=0]
    return min(vals) if vals else None

def ray_aabb(px,py,dx,dy,o:Obstacle):
    hw=max(o.w/2,o.r); hh=max(o.h/2,o.r); xmin,xmax=o.x-hw,o.x+hw; ymin,ymax=o.y-hh,o.y+hh
    tmin,tmax=-1e9,1e9
    for p,d,lo,hi in [(px,dx,xmin,xmax),(py,dy,ymin,ymax)]:
        if abs(d)<1e-9:
            if p<lo or p>hi:return None
        else:
            a=(lo-p)/d; b=(hi-p)/d
            if a>b:a,b=b,a
            tmin=max(tmin,a); tmax=min(tmax,b)
            if tmin>tmax:return None
    return tmin if tmin>=0 else tmax if tmax>=0 else None

def ray_wall(px,py,dx,dy):
    vals=[]
    if dx>0: vals.append((W-px)/dx)
    elif dx<0: vals.append((0-px)/dx)
    if dy>0: vals.append((H-py)/dy)
    elif dy<0: vals.append((0-py)/dy)
    vals=[t for t in vals if t>=0]; return min(vals) if vals else MAX_RANGE

def cast_ray(robot:Robot, rel_angle:float, obstacles:List[Obstacle], max_range=MAX_RANGE):
    a=robot.angle+rel_angle; dx,dy=math.cos(a),math.sin(a); best=ray_wall(robot.x,robot.y,dx,dy)
    for o in obstacles:
        if not o.active: continue
        t=ray_aabb(robot.x,robot.y,dx,dy,o) if o.kind in {"wall","gate"} else ray_circle(robot.x,robot.y,dx,dy,o)
        if t is not None and 0<t<best: best=t
    return float(min(max_range,max(best,0.0)))

def sense(robot, obstacles): return np.array([cast_ray(robot,a,obstacles) for a in SENSOR_ANGLES])

def collision(robot:Robot, obstacles:List[Obstacle], x=None,y=None):
    x=robot.x if x is None else x; y=robot.y if y is None else y
    for o in obstacles:
        if not o.active: continue
        if o.kind in {"wall","gate"}:
            hw=max(o.w/2,o.r)+robot.radius; hh=max(o.h/2,o.r)+robot.radius
            if abs(x-o.x)<=hw and abs(y-o.y)<=hh:return True
        elif math.hypot(x-o.x,y-o.y) <= o.r+robot.radius:return True
    return False

def goal_bearing(robot,goal):
    a=math.atan2(goal.y-robot.y,goal.x-robot.x); d=(a-robot.angle+math.pi)%(2*math.pi)-math.pi
    return d, math.hypot(goal.x-robot.x,goal.y-robot.y)

class SpikeEncoder:
    def __init__(self, window=16, max_range=MAX_RANGE): self.window=window; self.max_range=max_range
    def encode(self, distances, goal_angle=0.0, goal_distance=1.0, rng=None):
        rng=np.random.default_rng() if rng is None else rng
        # obstacle urgency: near objects -> more spikes
        u=np.clip(1-np.asarray(distances)/self.max_range,0,1)**1.35
        # goal left/right activity is a slow steering cue
        gl=np.clip(goal_angle/(math.pi/2),0,1); gr=np.clip(-goal_angle/(math.pi/2),0,1)
        rates=np.r_[u, gl, gr]
        spikes=np.zeros((self.window,len(rates)),dtype=np.int8)
        for j,r in enumerate(np.clip(rates,0,.92)):
            n=int(round(float(r)*self.window))
            if n>0: spikes[:n,j]=1
        return spikes, rates

class LIFLayer:
    def __init__(self, weights, leak=.82, threshold=1.8, reset=0.0):
        self.weights=np.asarray(weights,dtype=float); self.leak=leak; self.threshold=threshold; self.reset=reset
    def run(self, spikes):
        v=np.zeros(self.weights.shape[0]); counts=np.zeros(self.weights.shape[0]); traces=[]; out=[]
        for s in spikes:
            v=self.leak*v+self.weights@s
            fired=v>=self.threshold; counts+=fired
            v=np.where(fired,self.reset,v); out.append(fired.astype(np.int8)); traces.append(v.copy())
        return counts.astype(int),np.asarray(out),np.asarray(traces)

class SNNNavigator:
    ACTIONS=["LEFT","FORWARD","RIGHT","REVERSE"]
    def __init__(self, precision="FP32", seed=7):
        # inputs: LF,L,C,R,RF,goal_left,goal_right
        self.base=np.array([
            [ 1.40, 1.20, 0.60,-1.00,-0.50, 1.20,-0.50], # LEFT
            [-0.30,-0.60,-1.60,-0.60,-0.30, 0.40, 0.40], # FORWARD
            [-0.50,-1.00, 0.60, 1.20, 1.40,-0.50, 1.20], # RIGHT
            [ 0.02, 0.05, 0.35, 0.05, 0.02, 0.0, 0.0], # REVERSE
        ],dtype=float)
        self.precision=precision; self.encoder=SpikeEncoder(); self.rng=np.random.default_rng(seed)
        self.last=None
        self.readout=None
        model_path=os.environ.get('NEURONAV_MODEL',os.path.join(os.path.dirname(__file__),'..','models','navigation_readout.npz'))
        if os.path.isfile(model_path):
            with np.load(model_path) as data:
                self.readout=(data['W'].astype(float),data['b'].astype(float))
    def quantize(self,w):
        if self.precision=="FP32": return w.astype(np.float32)
        scale=max(np.max(np.abs(w))/127,1e-9); q=np.clip(np.rint(w/scale),-127,127).astype(np.int8); return q.astype(float)*scale
    def step(self,distances,goal_angle,goal_distance):
        spikes,rates=self.encoder.encode(distances,goal_angle,goal_distance,self.rng)
        w=self.quantize(self.base)
        lif=LIFLayer(w,leak=.82,threshold=1.8,reset=0)
        counts,out,traces=lif.run(spikes)
        # deterministic tie-breaking using goal bearing, but action remains SNN output
        if not np.any(counts):
            action="FORWARD"
        else:
            # Resolve left/right ties using the clearer side while retaining the SNN decision.
            best=np.flatnonzero(counts==counts.max())
            if len(best)>1 and 0 in best and 2 in best:
                action="LEFT" if distances[1] >= distances[3] else "RIGHT"
            else:
                action=self.ACTIONS[int(best[0])]
        if self.readout is not None:
            rw,rb=self.readout
            features=np.r_[counts / max(self.encoder.window,1), rates]
            if rw.shape==(4,len(features)) and rb.shape==(4,):
                logits=rw@features+rb
                action=self.ACTIONS[int(np.argmax(logits))]
        self.last=dict(spikes=spikes,rates=rates,counts=counts,traces=traces,weights=w,action=action)
        return action,self.last

class Navigator:
    """SNN proposal + hardware-style control unit. The SNN provides event-driven action evidence;
    the control unit combines that evidence with measured clearance and goal bearing before issuing motion."""
    def __init__(self, vehicle="rover", precision="FP32", seed=7):
        self.snn=SNNNavigator(precision,seed); self.vehicle=vehicle; self.prev_action="FORWARD"
        self.avoid_dir=None; self.reverse_timer=0
    def decide(self,dist,goal_angle,goal_distance):
        snn_action,info=self.snn.step(dist,goal_angle,goal_distance)
        c=info['counts'].astype(float); d=np.asarray(dist,float)
        # Measured clearance terms; higher is safer.
        left_clear=(d[0]+d[1])/(2*MAX_RANGE); center_clear=d[2]/MAX_RANGE; right_clear=(d[3]+d[4])/(2*MAX_RANGE)
        goal_left=float(np.clip(goal_angle/(math.pi/2),0,1)); goal_right=float(np.clip(-goal_angle/(math.pi/2),0,1))
        scores=np.zeros(4)
        scores[0]=c[0] + 8*left_clear + 3.5*goal_left
        scores[1]=c[1] + 7*center_clear + 1.5*(1-abs(goal_angle)/(math.pi/2))
        scores[2]=c[2] + 8*right_clear + 3.5*goal_right
        scores[3]=c[3] + (10.0 if (d[1]<5 and d[2]<5 and d[3]<5) else 0.0)
        # Safety envelope: when the center corridor is closing, don't permit FORWARD to win.
        if d[2] < 13:
            scores[1] -= 18*(13-d[2])/13
        if d[2] < 5 and min(d[1],d[3]) < 5:
            scores[3] += 12
        # If the path is open, goal alignment controls the gentle steering; SNN still contributes.
        if d[2] > 16 and abs(goal_angle) > math.radians(9):
            scores[1] -= 3.0
        # Stateful obstacle-avoidance gate prevents left/right oscillation around the same obstacle.
        if self.reverse_timer > 0:
            action="REVERSE"; self.reverse_timer -= 1
        elif d[2] < 5.5 and d[1] < 6.5 and d[3] < 6.5:
            self.reverse_timer=10; action="REVERSE"
        elif self.avoid_dir is not None and d[2] < 18:
            action=self.avoid_dir
        elif d[2] < 16:
            self.avoid_dir="LEFT" if (left_clear + 0.10*goal_left) >= (right_clear + 0.10*goal_right) else "RIGHT"
            action=self.avoid_dir
        else:
            self.avoid_dir=None
            idx=int(np.argmax(scores)); action=SNNNavigator.ACTIONS[idx]
        info['control_scores']=scores; info['snn_action']=snn_action; info['trained_model_loaded']=self.snn.readout is not None
        self.prev_action=action; return action,info

def advance(robot,action,dt,obstacles):
    old=(robot.x,robot.y,robot.angle); hit=False
    if action=="LEFT": robot.angle += robot.turn_rate*dt; speed=robot.speed*.86
    elif action=="RIGHT": robot.angle -= robot.turn_rate*dt; speed=robot.speed*.86
    elif action=="REVERSE": speed=-robot.speed*.65
    else: speed=robot.speed
    nx=robot.x+math.cos(robot.angle)*speed*dt; ny=robot.y+math.sin(robot.angle)*speed*dt
    if collision(robot,obstacles,nx,ny):
        hit=True
        # safety/control unit: slide by turning toward free space instead of penetrating an obstacle
        left_angle=robot.angle+math.pi/2; right_angle=robot.angle-math.pi/2
        lx=robot.x+math.cos(left_angle)*1.2; ly=robot.y+math.sin(left_angle)*1.2
        rx=robot.x+math.cos(right_angle)*1.2; ry=robot.y+math.sin(right_angle)*1.2
        if not collision(robot,obstacles,lx,ly): robot.angle=left_angle
        elif not collision(robot,obstacles,rx,ry): robot.angle=right_angle
        nx,ny=robot.x,robot.y
    robot.x=float(np.clip(nx,2.0,W-2.0)); robot.y=float(np.clip(ny,2.0,H-2.0))
    return old,hit

def simulate(name,steps=500,dt=.16,vehicle="rover",precision="FP32",seed=7,controller="baseline",model_path=None):
    sc=scenario(name,seed); robot=Robot(*sc.start,vehicle=vehicle)
    if controller == "baseline":
        nav=Navigator(vehicle,precision,seed)
    elif controller == "trained":
        from .learned import LearnedNavigator
        nav=LearnedNavigator(vehicle,precision,seed,model_path=model_path)
    elif controller == "hybrid":
        from .learned import HybridNavigator
        nav=HybridNavigator(vehicle,precision,seed,model_path=model_path)
    elif controller == "planner_hybrid":
        from .planner import PlannerHybridNavigator
        nav=PlannerHybridNavigator(vehicle,precision,seed,model_path=model_path)
    elif controller == "sensor_planner":
        from .sensor_planner import SensorPlannerNavigator
        nav=SensorPlannerNavigator(vehicle,precision,seed,model_path=model_path)
    elif controller == "memory_hybrid":
        from .learned import MemoryHybridNavigator
        nav=MemoryHybridNavigator(vehicle,precision,seed,model_path=model_path)
    else:
        raise ValueError("controller must be baseline, trained, hybrid or memory_hybrid")
    records=[]; collisions=0; blocked=0; reached=False; overrides=0; disagreements=0; recovery_steps=0; recovery_activations=0
    for t in range(steps):
        for o in sc.obstacles:o.step(dt)
        if hasattr(nav,"observe_environment"):
            nav.observe_environment(robot,sc)
        if hasattr(nav,"observe_pose"):
            nav.observe_pose(robot,sc.goal)
        d=sense(robot,sc.obstacles); ga,gd=goal_bearing(robot,sc.goal); action,info=nav.decide(d,ga,gd)
        before=robot.pose().copy(); _,hit=advance(robot,action,dt,sc.obstacles)
        if hasattr(nav, "observe"):
            nav.observe(robot, hit, sc.goal)
        recovery_steps += int(info.get("recovery_active", False))
        recovery_activations += int(info.get("recovery_started", False))
        blocked+=int(hit); overrides+=int(info.get("safety_override",False)); disagreements+=int(action != info.get("snn_action",action)); reached=gd<=sc.goal.radius or math.hypot(robot.x-sc.goal.x,robot.y-sc.goal.y)<=sc.goal.radius
        records.append(dict(t=t,time=t*dt,x=robot.x,y=robot.y,angle=robot.angle,L= d[1],C=d[2],R=d[3],LF=d[0],RF=d[4],goal_angle=ga,goal_distance=gd,action=action,collided=hit,spike_counts=info['counts'].copy(),membrane=info['traces'][-1].copy(),recovery_active=bool(info.get('recovery_active',False)),recovery_started=bool(info.get('recovery_started',False)),recovery_reason=info.get('recovery_reason','none'),navigation_mode=info.get('navigation_mode',controller),visited_cells=info.get('visited_cells',0),obstacles=[copy.copy(o) for o in sc.obstacles]))
        if reached:break
    path=sum(math.hypot(records[i]['x']-records[i-1]['x'],records[i]['y']-records[i-1]['y']) for i in range(1,len(records)))
    return sc,robot,records,dict(scenario=name,controller=controller,steps=len(records),collisions=blocked,reached_goal=reached,path_length=path,goal_distance=math.hypot(robot.x-sc.goal.x,robot.y-sc.goal.y),blocked_motion_events=blocked,safety_overrides=overrides,proposal_disagreements=disagreements,recovery_steps=recovery_steps,recovery_activations=recovery_activations,avg_spikes=float(np.mean([np.mean(r['spike_counts']) for r in records])))
