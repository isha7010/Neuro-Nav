"""Learned spike-feature readout with an explicit safety supervisor.

This is a trained linear readout of LIF spike counts and encoder rates,
not end-to-end surrogate-gradient SNN training or FPGA execution.
"""
from pathlib import Path
import math
import numpy as np
from .core import Navigator, SNNNavigator, MAX_RANGE

ROOT = Path(__file__).resolve().parents[1]

class LearnedNavigator(Navigator):
    def __init__(self, vehicle='rover', precision='INT8', seed=7, model_path=None):
        super().__init__(vehicle, precision, seed)
        if precision not in ('FP32','INT8'):
            raise ValueError('precision must be FP32 or INT8')
        default = 'navigation_readout_int8.npz' if precision == 'INT8' else 'navigation_readout.npz'
        self.model_path = Path(model_path) if model_path else ROOT / 'models' / default
        if not self.model_path.is_file():
            raise FileNotFoundError(f'Missing trained readout: {self.model_path}. Run notebooks 02 and 03.')
        with np.load(self.model_path) as z:
            self.weights = np.asarray(z['W'], dtype=np.float64)
            self.bias = np.asarray(z['b'], dtype=np.float64)
        if self.weights.shape != (4, 11) or self.bias.shape != (4,):
            raise ValueError(f'Expected weights (4,11) and bias (4,), got {self.weights.shape}, {self.bias.shape}')
        self.last_action = 'FORWARD'
        self.reverse_steps = 0
        self.avoid_dir = None

    def decide(self, dist, goal_angle, goal_distance):
        # Compute real LIF spike counts, not merely a static sensor classifier.
        _, info = self.snn.step(dist, goal_angle, goal_distance)
        features = np.r_[info['counts']/self.snn.encoder.window, info['rates']]
        logits = self.weights @ features + self.bias
        proposal = SNNNavigator.ACTIONS[int(np.argmax(logits))]
        d = np.asarray(dist, dtype=float)
        left = (d[0]+d[1])/2
        right = (d[3]+d[4])/2
        action = proposal
        reason = 'trained_readout'
        # Hard safety supervisor, explicitly separate from learned decision.
        if self.reverse_steps > 0:
            action = 'REVERSE'
            self.reverse_steps -= 1
            reason = 'reverse_recovery'
        elif d[2] < 5.5 and d[1] < 6.5 and d[3] < 6.5:
            action = 'REVERSE'
            self.reverse_steps = 8
            reason = 'blocked_front'
        elif d[2] < 14:
            if self.avoid_dir is None:
                self.avoid_dir = 'LEFT' if left + max(goal_angle,0)*2 >= right + max(-goal_angle,0)*2 else 'RIGHT'
            action = self.avoid_dir
            reason = 'obstacle_avoidance'
        else:
            self.avoid_dir = None
            if action == 'REVERSE' and d[2] > 10:
                action = 'FORWARD'
                reason = 'suppress_unsafe_reverse'
            elif action == 'FORWARD' and abs(goal_angle) > math.radians(14) and d[2] > 18:
                action = 'LEFT' if goal_angle > 0 else 'RIGHT'
                reason = 'goal_alignment'
        info.update(action=action, snn_action=proposal, trained_proposal=proposal,
                    logits=logits, safety_override=(action != proposal),
                    override_reason=reason, trained_model_loaded=True,
                    model_path=str(self.model_path))
        self.last_action = action
        return action, info


class HybridNavigator(LearnedNavigator):
    """Adaptive software recovery supervisor around the learned SNN readout.

    Recovery is a fallback, NOT FPGA execution or a trained SNN action.
    Once stalled, baseline is allowed to continue until a meaningful new
    best goal distance is reached; otherwise it persists (no oscillating
    fixed-length recovery timer).
    """
    def __init__(self, vehicle='rover', precision='INT8', seed=7, model_path=None,
                 stall_window=45, min_progress=2.5, blocked_limit=6,
                 min_recovery_steps=120, release_progress=10.0,
                 cooldown_steps=100):
        super().__init__(vehicle, precision, seed, model_path=model_path)
        from collections import deque
        self.baseline = Navigator(vehicle, precision, seed)
        self.history = deque(maxlen=stall_window)
        self.min_progress = min_progress
        self.blocked_limit = blocked_limit
        self.min_recovery_steps = min_recovery_steps
        self.release_progress = release_progress
        self.cooldown_steps = cooldown_steps
        self.cooldown = 0
        self.recovery_active = False
        self.recovery_steps = 0
        self.recovery_count = 0
        self.recovery_entry_distance = float('inf')
        self.best_distance = float('inf')
        self.blocked_streak = 0
        self.pending_reason = None
        self.last_reason = 'trained'

    def observe(self, robot, blocked, goal):
        distance = math.hypot(robot.x - goal.x, robot.y - goal.y)
        self.best_distance = min(self.best_distance, distance)
        self.history.append(distance)
        self.blocked_streak = self.blocked_streak + 1 if blocked else 0
        if self.cooldown > 0:
            self.cooldown -= 1
        if self.recovery_active:
            self.recovery_steps += 1
            # Avoid immediate switching back to a previously failed policy.
            if (self.recovery_steps >= self.min_recovery_steps
                    and distance <= self.recovery_entry_distance - self.release_progress
                    and self.cooldown == 0):
                self.recovery_active = False
                self.cooldown = self.cooldown_steps
                self.history.clear()
                self.blocked_streak = 0
                self.avoid_dir = None
                self.reverse_steps = 0
            return
        if self.cooldown > 0:
            return
        if self.blocked_streak >= self.blocked_limit:
            self.pending_reason = 'repeated_blocked_motion'
        elif len(self.history) == self.history.maxlen:
            if self.history[0] - distance < self.min_progress:
                self.pending_reason = 'insufficient_goal_progress'

    def decide(self, dist, goal_angle, goal_distance):
        started = False
        if self.pending_reason and not self.recovery_active:
            self.recovery_active = True
            self.recovery_count += 1
            self.recovery_steps = 0
            self.recovery_entry_distance = goal_distance
            self.last_reason = self.pending_reason
            self.pending_reason = None
            self.history.clear()
            self.baseline.avoid_dir = None
            self.baseline.reverse_timer = 0
            started = True
        if self.recovery_active:
            action, info = self.baseline.decide(dist, goal_angle, goal_distance)
            info.update(recovery_active=True, recovery_started=started,
                        recovery_reason=self.last_reason,
                        safety_override=False)
            return action, info
        action, info = super().decide(dist, goal_angle, goal_distance)
        info.update(recovery_active=False, recovery_started=False,
                    recovery_reason='none')
        return action, info

class MemoryHybridNavigator(LearnedNavigator):
    """Memory-aware SNN supervisor; no privileged map/obstacle positions.

    A small quantized visited-cell table detects revisits. When trapped, it
    delegates to the baseline for the remainder of the episode to avoid
    repeatedly re-entering the same failed learned policy.
    """
    def __init__(self, vehicle='rover', precision='INT8', seed=7, model_path=None,
                 cell_size=5.0, revisit_limit=4, stall_window=30,
                 min_progress=3.0, min_x_progress=1.0):
        super().__init__(vehicle, precision, seed, model_path)
        from collections import deque, Counter
        self.baseline = Navigator(vehicle, precision, seed)
        self.cell_size = cell_size
        self.revisit_limit = revisit_limit
        self.history = deque(maxlen=stall_window)
        self.cell_history = deque(maxlen=stall_window*4)
        self.visits = Counter()
        self.min_progress = min_progress
        self.min_x_progress = min_x_progress
        self.fallback = False
        self.pending_reason = None
        self.recovery_count = 0
        self.blocked_streak = 0
        self.last_x = None

    def observe(self, robot, blocked, goal):
        cell = (int(robot.x/self.cell_size), int(robot.y/self.cell_size))
        self.visits[cell] += 1
        self.cell_history.append(cell)
        d = math.hypot(robot.x-goal.x, robot.y-goal.y)
        self.history.append((robot.x, d))
        self.blocked_streak = self.blocked_streak+1 if blocked else 0
        if self.fallback: return
        if self.blocked_streak >= 4:
            self.pending_reason = 'repeated_blocked_motion'
        elif len(self.history) == self.history.maxlen:
            x0,d0 = self.history[0]
            if d0-d < self.min_progress and robot.x-x0 < self.min_x_progress:
                self.pending_reason = 'stalled_and_revisiting'
        if len(self.cell_history) >= 35:
            recent = list(self.cell_history)[-35:]
            if recent.count(cell) >= self.revisit_limit and len(set(recent)) <= 9:
                self.pending_reason = 'revisited_local_cells'

    def decide(self, dist, goal_angle, goal_distance):
        started = False
        if self.pending_reason and not self.fallback:
            self.fallback = True
            self.recovery_count += 1
            started = True
            self.last_reason = self.pending_reason
            self.pending_reason = None
            self.baseline.avoid_dir = None
            self.baseline.reverse_timer = 0
        if self.fallback:
            action, info = self.baseline.decide(dist, goal_angle, goal_distance)
            info.update(recovery_active=True, recovery_started=started,
                        recovery_reason=self.last_reason, safety_override=False,
                        navigation_mode='baseline_fallback',
                        visited_cells=len(self.visits))
        else:
            action, info = super().decide(dist, goal_angle, goal_distance)
            info.update(recovery_active=False, recovery_started=False,
                        recovery_reason='none', navigation_mode='trained',
                        visited_cells=len(self.visits))
        return action, info
