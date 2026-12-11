"""Experimental sensor-derived map planner. Never receives the scenario object.
SNN inference is computed for comparison, but route selection is A* supervised.
"""
import math
from .learned import LearnedNavigator
from .sensor_map import SensorMap

class SensorPlannerNavigator(LearnedNavigator):
    def __init__(self, vehicle='rover', precision='INT8', seed=7, model_path=None):
        super().__init__(vehicle, precision, seed, model_path)
        self.mapping = SensorMap()
        self.robot = None
        self.goal = None
        self.path = []
        self.tick = 0
        self.last_blocked = False
        self.replans = 0

    def observe_pose(self, robot, goal):
        self.robot, self.goal = robot, goal

    def observe(self, robot, blocked, goal):
        self.last_blocked = bool(blocked)

    def decide(self, dist, goal_angle, goal_distance):
        if self.robot is None: raise RuntimeError('observe_pose must precede decide')
        r = self.robot
        self.mapping.update(r.x, r.y, r.angle, dist)
        _, info = self.snn.step(dist, goal_angle, goal_distance)
        if not self.path or self.last_blocked or self.tick % 12 == 0:
            self.path = self.mapping.path((r.x,r.y), (self.goal.x,self.goal.y))
            self.replans += 1
        self.tick += 1
        while self.path and math.hypot(r.x-self.path[0][0], r.y-self.path[0][1]) < 1.6:
            self.path.pop(0)
        target = self.path[0] if self.path else (self.goal.x, self.goal.y)
        bearing = math.atan2(target[1]-r.y, target[0]-r.x)
        delta = (bearing-r.angle+math.pi) % (2*math.pi)-math.pi
        action = 'LEFT' if delta > 0.26 else 'RIGHT' if delta < -0.26 else 'FORWARD'
        if dist[2] < 3.0 and action == 'FORWARD':
            action = 'LEFT' if dist[1] > dist[3] else 'RIGHT'
        info.update(snn_action=info['action'], safety_override=action != info['action'],
                    navigation_mode='sensor_planner', recovery_active=True,
                    recovery_started=False, recovery_reason='sensor_occupancy_astar',
                    visited_cells=int((self.mapping.visits > 0).sum()))
        return action, info
