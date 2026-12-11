"""Map-assisted A* reference controller. Uses scenario obstacle positions.
NOT sensor-only, NOT an FPGA SNN implementation; used as an upper-bound
navigation reference while developing a local memory-based supervisor.
"""
import heapq, math
import numpy as np
from .core import W,H,collision,Navigator,Robot
from .learned import LearnedNavigator

class PlannerHybridNavigator(LearnedNavigator):
    def __init__(self,vehicle='rover',precision='INT8',seed=7,model_path=None):
        super().__init__(vehicle,precision,seed,model_path)
        self.robot=None;self.sc=None;self.path=[];self.replans=0
        self.prev_blocked=False
        self.grid=2.0
        self.recovery_count=0

    def observe_environment(self,robot,sc):
        self.robot=robot;self.sc=sc

    def observe(self,robot,blocked,goal):
        self.prev_blocked=blocked

    def plan(self):
        step=self.grid; nx=int(W/step)+1;ny=int(H/step)+1
        robot=self.robot;sc=self.sc
        def cell(x,y):return (max(1,min(nx-2,round(x/step))),max(1,min(ny-2,round(y/step))))
        start=cell(robot.x,robot.y);target=cell(sc.goal.x,sc.goal.y)
        # Static map planning; moving agents handled by the runtime collision shield.
        obs=[o for o in sc.obstacles if o.kind not in ('vehicle','drone')]
        def free(n):
            x,y=n[0]*step,n[1]*step
            return 2.5<=x<=W-2.5 and 2.5<=y<=H-2.5 and not collision(robot,obs,x,y)
        dirs=[(dx,dy) for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy]
        q=[(0,start)];dist={start:0};parent={};done=set()
        while q:
            _,u=heapq.heappop(q)
            if u in done:continue
            done.add(u)
            if math.hypot(u[0]-target[0],u[1]-target[1])<=1.5:
                path=[u]
                while path[-1] in parent:path.append(parent[path[-1]])
                path.reverse();self.path=[(a*step,b*step) for a,b in path[1:]]
                self.replans+=1
                return True
            for dx,dy in dirs:
                v=(u[0]+dx,u[1]+dy)
                if v in done or not free(v):continue
                if dx and dy and (not free((u[0]+dx,u[1])) or not free((u[0],u[1]+dy))):continue
                ng=dist[u]+math.hypot(dx,dy)
                if ng<dist.get(v,float('inf')):
                    dist[v]=ng;parent[v]=u
                    h=math.hypot(v[0]-target[0],v[1]-target[1])
                    heapq.heappush(q,(ng+h,v))
        self.path=[];return False

    def decide(self,dist,goal_angle,goal_distance):
        _,info=self.snn.step(dist,goal_angle,goal_distance)
        if not self.path or self.prev_blocked:
            self.plan()
        while self.path and math.hypot(self.robot.x-self.path[0][0],self.robot.y-self.path[0][1])<1.5:
            self.path.pop(0)
        if not self.path:
            target=(self.sc.goal.x,self.sc.goal.y)
        else:
            # Pursue a lookahead waypoint for smoother steering.
            target=self.path[0]
        desired=math.atan2(target[1]-self.robot.y,target[0]-self.robot.x)
        delta=(desired-self.robot.angle+math.pi)%(2*math.pi)-math.pi
        if abs(delta)>0.26:
            action='LEFT' if delta>0 else 'RIGHT'
        else:action='FORWARD'
        if dist[2]<2.5 and action=='FORWARD':action='LEFT' if dist[1]>dist[3] else 'RIGHT'
        info.update(snn_action=info.get('action'),safety_override=(action!=info.get('action')),
                    recovery_active=True,recovery_started=False,recovery_reason='map_assisted_astar',
                    navigation_mode='map_assisted_astar',visited_cells=0)
        return action,info
