"""Task 11B.1 Session B goal sequencing for motion-dependent fault cases (pure Python, no ROS imports).

The b05 defect: goals simply alternated between the outbound target and the start pose. Goal 1 was cancelled after its
fault window ~0.25 m out, so goal 2 (back to the start pose) was a ~0.25 m leg; the movement gate (>= 0.20 m displacement
while >= 0.05 m/s) was never met and the limiter fault was correctly withheld, leaving B3 not evaluable.

Rule used instead (it can only refuse a fault case, never admit one the movement and fault gates would refuse):
  * a leg starts from the FRESH ground-truth rest pose measured after the previous goal's cancel/result was confirmed
    (not from the planned pose), so a cancellation part-way cannot silently shorten the next experiment;
  * the goal is chosen among the preregistered poses only (Session B: the outbound target and the start pose; no new
    map geometry): the one farthest from the current pose;
  * the leg must be at least `min_leg_m` long, otherwise no goal is sent, no fault is injected, and the reason is
    recorded. MIN_LEG_M = 3 x the 0.20 m movement-gate displacement: when the gate can first fire at least 0.40 m
    (4 x the 0.10 m xy goal tolerance) of the leg remain, so the goal cannot complete during the pre-fault checks.
    Evidence: the 1.0 m legs of b03/b05 reached the gate and were signalled at ~0.21 m; the 0.25 m leg never did;
  * motion counts for the case only when it made progress toward THIS goal (distance to the goal decreased), which
    replaces the old alternate-direction proxy: re-sending the outbound goal moves in the same direction as before.
"""

import math

MIN_LEG_M = 0.60


def leg_length(pose, goal):
    """Straight-line distance between (x, y, ...) pose and (x, y, ...) goal."""
    return math.hypot(goal[0] - pose[0], goal[1] - pose[1])


def choose_fault_leg(pose, candidates, min_leg_m=MIN_LEG_M):
    """(goal or None, info). `pose` is the fresh rest pose (x, y); `candidates` the preregistered goal poses."""
    if not candidates:
        raise ValueError('no candidate goals')
    if not (math.isfinite(min_leg_m) and min_leg_m > 0):
        raise ValueError('min_leg_m must be positive and finite')
    if pose is None or not all(math.isfinite(v) for v in pose[:2]):
        return None, {'reason': 'no valid rest pose', 'pose': pose}
    lengths = [leg_length(pose, c) for c in candidates]
    best = max(range(len(candidates)), key=lambda i: lengths[i])       # ties: first preregistered candidate
    info = {'pose': tuple(pose[:2]), 'candidates': [tuple(c) for c in candidates],
            'lengths_m': [round(x, 4) for x in lengths], 'min_leg_m': min_leg_m, 'chosen': best}
    if lengths[best] < min_leg_m:
        info.update(chosen=None, reason='longest leg %.3f m < %.3f m' % (lengths[best], min_leg_m))
        return None, info
    return tuple(candidates[best]), info


def progress_toward(start, now, goal):
    """Decrease of the straight-line distance to `goal` from `start` to `now` (m; positive = closer)."""
    return leg_length(start, goal) - leg_length(now, goal)
