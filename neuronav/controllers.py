"""Shared controller factory for 2D/3D visualizations."""
from .core import Navigator

CONTROLLERS = ('baseline', 'trained', 'hybrid', 'memory_hybrid', 'planner_hybrid', 'sensor_planner')

def create_controller(name, vehicle='rover', precision='INT8', seed=7):
    if name == 'baseline':
        return Navigator(vehicle, precision, seed)
    if name == 'trained':
        from .learned import LearnedNavigator
        cls = LearnedNavigator
    elif name == 'hybrid':
        from .learned import HybridNavigator
        cls = HybridNavigator
    elif name == 'memory_hybrid':
        from .learned import MemoryHybridNavigator
        cls = MemoryHybridNavigator
    elif name == 'planner_hybrid':
        from .planner import PlannerHybridNavigator
        cls = PlannerHybridNavigator
    elif name == 'sensor_planner':
        from .sensor_planner import SensorPlannerNavigator
        cls = SensorPlannerNavigator
    else:
        raise ValueError(f'Unknown controller {name!r}; choose from {CONTROLLERS}')
    return cls(vehicle, precision, seed)

def tick_controller(nav, robot, sc, dt=.16):
    """One simulation step, matching core.simulate's observer order."""
    from .core import sense, goal_bearing, advance
    import math
    for o in sc.obstacles:
        o.step(dt)
    if hasattr(nav, 'observe_environment'):
        nav.observe_environment(robot, sc)
    if hasattr(nav, 'observe_pose'):
        nav.observe_pose(robot, sc.goal)
    distances = sense(robot, sc.obstacles)
    goal_angle, goal_distance = goal_bearing(robot, sc.goal)
    action, info = nav.decide(distances, goal_angle, goal_distance)
    _, blocked = advance(robot, action, dt, sc.obstacles)
    if hasattr(nav, 'observe'):
        nav.observe(robot, blocked, sc.goal)
    reached = math.hypot(robot.x-sc.goal.x, robot.y-sc.goal.y) <= sc.goal.radius
    return action, info, distances, blocked, reached
