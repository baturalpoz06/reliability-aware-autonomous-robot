"""Task 11B.1 Session B leg selection (fault_legs.py), including the b05 goal-sequencing regression."""

import math

import pytest

from rar_sim_bringup import fault_legs as fl

START = (-2.0, -0.5, 0.0)          # shipped default start pose (preregistered)
OUT = (-1.0, -0.5, 0.0)            # preregistered first target
CANDIDATES = [OUT, START]
# b05 (live/b05/events.jsonl): rest pose after the supervisor case, at goal2_goal_sent.
B05_REST = (-1.746471289116596, -0.510621134331897)


def test_b05_regression_old_alternation_was_too_short_new_rule_resends_outbound():
    old_goal2 = CANDIDATES[1 % 2]                                  # the old rule: goals[i % 2]
    assert fl.leg_length(B05_REST, old_goal2) == pytest.approx(0.2537, abs=1e-3)
    assert fl.leg_length(B05_REST, old_goal2) < fl.MIN_LEG_M           # would now be refused
    goal, info = fl.choose_fault_leg(B05_REST, CANDIDATES)
    assert goal == OUT and info['chosen'] == 0
    assert info['lengths_m'][0] == pytest.approx(0.7466, abs=1e-3) and info['lengths_m'][0] >= fl.MIN_LEG_M


def test_first_leg_from_start_is_the_preregistered_one_metre_leg():
    goal, info = fl.choose_fault_leg(START[:2], CANDIDATES)
    assert goal == OUT and info['lengths_m'] == [1.0, 0.0]


def test_no_eligible_leg_refuses_with_reason():
    mid = (-1.5, -0.5)                                              # 0.5 m from both candidates
    goal, info = fl.choose_fault_leg(mid, CANDIDATES)
    assert goal is None and info['chosen'] is None and '<' in info['reason']
    assert fl.choose_fault_leg(mid, CANDIDATES, min_leg_m=0.5)[0] == OUT   # tie: first preregistered candidate


@pytest.mark.parametrize('pose', [None, (math.nan, -0.5), (-2.0, math.inf)])
def test_invalid_pose_is_refused(pose):
    goal, info = fl.choose_fault_leg(pose, CANDIDATES)
    assert goal is None and info['reason'] == 'no valid rest pose'


@pytest.mark.parametrize('bad', [0.0, -1.0, math.nan, math.inf])
def test_invalid_minimum_raises(bad):
    with pytest.raises(ValueError):
        fl.choose_fault_leg(START, CANDIDATES, min_leg_m=bad)
    with pytest.raises(ValueError):
        fl.choose_fault_leg(START, [])


def test_min_leg_is_three_movement_gates_and_leaves_four_goal_tolerances():
    assert fl.MIN_LEG_M == pytest.approx(3 * 0.20)
    assert fl.MIN_LEG_M - 0.20 == pytest.approx(4 * 0.10)


def test_progress_toward_replaces_alternation():
    # re-sent outbound goal after b05's supervisor case: same direction as goal 1, but progress toward the goal
    assert fl.progress_toward(B05_REST, (B05_REST[0] + 0.2, B05_REST[1]), OUT) == pytest.approx(0.2, abs=1e-3)
    assert fl.progress_toward(B05_REST, (B05_REST[0] - 0.2, B05_REST[1]), OUT) < 0      # moving away
    assert fl.progress_toward(B05_REST, B05_REST, OUT) == 0.0                           # no motion: not toward
