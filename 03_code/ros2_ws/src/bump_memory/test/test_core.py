import math

import numpy as np
import pytest

from bump_memory.core import suite
from bump_memory.core.grid import Grid, astar
from bump_memory.core.memory import (INVISIBLE, UNSEEN, VISIBLE, CollisionMemory, MemoryParams,
                                     classify_contact)
from bump_memory.core.reaction import reaction_offset, reaction_weight

X = np.array([1.0, 0.0, 0.0])


def mem(mode="c2", **kw):
    return CollisionMemory(MemoryParams(mode=mode, **kw))


# --- reaction (paper Eqs. 6-7)
def test_reaction_without_map_is_opposite_and_two_l():
    assert np.allclose(reaction_offset([2, 0, 0], 0.4), [-0.8, 0, 0])


def test_reaction_weight_limits():
    assert reaction_weight(0.4 + 1e-9, 0.4, 2.0) == pytest.approx(1.0, abs=1e-6)
    assert reaction_weight(2.0, 0.4, 2.0) == pytest.approx(0.0)
    assert reaction_weight(0.3, 0.4, 2.0) == 0.0 and reaction_weight(2.1, 0.4, 2.0) == 0.0


def test_reaction_leans_away_from_mapped_wall():
    off = reaction_offset(X, 0.4, dist=0.6, grad=[0, 1, 0])
    assert off[0] < 0 and off[1] > 0 and np.linalg.norm(off) <= 0.8 + 1e-9


def test_reaction_rejects_zero_direction():
    with pytest.raises(ValueError):
        reaction_offset([0, 0, 0], 0.4)


# --- LiDAR evidence
def test_evidence_classes():
    p = MemoryParams()
    assert classify_contact([[0.45, 0, 0]], X, 0.4, p) == VISIBLE
    assert classify_contact([[3.0, 0, 0]], X, 0.4, p) == INVISIBLE       # beam went through
    assert classify_contact(np.empty((0, 3)), X, 0.4, p) == INVISIBLE    # no return at all
    assert classify_contact([[0, 0.45, 0]], X, 0.4, p) == INVISIBLE      # return outside the cone
    assert classify_contact([[0.45, 0, 0]], [0, 0, -1], 0.4, p) == UNSEEN


# --- memory
def test_contact_point_and_patch():
    m = mem()
    k = m.add_hit([1, 2, 1.2], X, 0.0)
    assert np.allclose(k.center, [1.4, 2, 1.2])
    pts = m.patch_points(k)
    assert np.allclose(pts[:, 0], 1.4)
    assert np.linalg.norm(pts - k.center, axis=1).max() <= 0.4 + 1e-9


@pytest.mark.parametrize("cls,tau", [(INVISIBLE, 600), (UNSEEN, 60), (VISIBLE, 10)])
def test_belief_decay(cls, tau):
    m = mem()
    k = m.add_hit([0, 0, 1], X, 5.0, cls)
    assert m.belief(k, 5.0) == 1.0
    assert m.belief(k, 5.0 + tau) == pytest.approx(math.exp(-1))
    m.update(5.0 + 4 * tau)
    assert m.marks == []


def test_lethal_only_after_second_hit_then_fades():
    m = mem()
    k = m.add_hit([0, 0, 1], X, 0.0)
    assert not m.is_lethal(k, 0.0)
    m.add_hit([0, 0.1, 1], X, 10.0)
    assert len(m.marks) == 1 and k.hits == 2 and m.is_lethal(k, 10.0)
    assert m.is_lethal(k, 10 + 600 * math.log(2) - 1)
    assert not m.is_lethal(k, 10 + 600 * math.log(2) + 1)


def test_double_trigger_is_one_hit():
    m = mem()
    k = m.add_hit([0, 0, 1], X, 0.0)
    m.add_hit([0, 0, 1], X, 0.5)
    assert k.hits == 1


def test_far_hit_is_new_mark():
    m = mem()
    m.add_hit([0, 0, 1], X, 0.0)
    m.add_hit([0, 0.31, 1], X, 5.0)
    assert len(m.marks) == 2


def test_permanent_never_forgets():
    m = mem("permanent")
    k = m.add_hit([0, 0, 1], X, 0.0, VISIBLE)
    m.update(1e6)
    assert m.marks == [k] and m.is_lethal(k, 1e6) and m.speed_limit([0, 0, 1], 1e6) == math.inf


def test_speed_limit_only_near_unconfirmed():
    m = mem()
    m.add_hit([0, 0, 1], X, 0.0)
    assert m.speed_limit([0, 0, 1], 1.0) == 0.3 and m.speed_limit([-3, 0, 1], 1.0) == math.inf
    m.add_hit([0, 0, 1], X, 5.0)
    assert m.speed_limit([0, 0, 1], 5.0) == math.inf


# --- grid
def test_grid_marks_and_clears():
    g = Grid(0, 0, 4, 4)
    for _ in range(3):
        g.integrate(np.array([0.5, 2.0]), np.array([[3.05, 2.0]]))
    assert g.occupied[g.cell([3.05, 2.0])]
    for _ in range(8):
        g.integrate(np.array([0.5, 2.0]), np.array([[3.85, 2.0]]))
    assert not g.occupied[g.cell([3.05, 2.0])]


def test_gradient_points_away_from_wall():
    g = Grid(0, 0, 4, 4)
    g.logodds[:, 30] = 3
    d, grad = g.distance_and_gradient([2.0, 2.0])
    assert d == pytest.approx(1.0, abs=0.11) and grad[0] < 0


def test_astar_soft_cost_detours_but_stays_reachable():
    blocked = np.zeros((40, 40), bool)
    cost = np.zeros((40, 40))
    blocked[:, 20] = True
    blocked[5:8, 20] = blocked[30:33, 20] = False          # near and far opening
    near = astar(cost, blocked, (6, 5), (6, 35))
    assert (6, 20) in near
    cost[5:8, 19:22] = 50
    assert any(n[1] == 20 and n[0] >= 30 for n in astar(cost, blocked, (6, 5), (6, 35)))
    blocked[30:33, 20] = True                              # only the marked opening is left
    assert astar(cost, blocked, (6, 5), (6, 35)) is not None
    blocked[5:8, 20] = True
    assert astar(cost, blocked, (6, 5), (6, 35)) is None


# --- scenario suite (S1, S2)
def test_suite_split_sizes_and_no_overlap():
    for s, n in (("S1", (15, 6, 9)), ("S2", (10, 4, 6))):
        parts = [suite.worlds(s, k) for k in ("train", "cal", "test")]
        assert tuple(map(len, parts)) == n and len(set(sum(parts, []))) == sum(n)


def test_suite_is_deterministic_and_s1_is_solvable_without_opening_glass():
    for name in suite.worlds("S1", "train") + suite.worlds("S1", "cal") + suite.worlds("S1", "test"):
        w = suite.spec(name)
        assert w == suite.spec(name) and 1 <= len(w["panes"]) <= 4
        for wall in w["walls"]:
            glass = sum(abs(p["x"] + 0.12 - wall["x"]) < 1e-6 for p in w["panes"])
            assert len(wall["openings"]) == glass + 1


def test_phantom_needs_no_obstacle_nearby():
    w = suite.spec("door")
    assert not suite.is_phantom((3.9, 0.0), suite.true_obstacles(w, False, False))
    assert suite.is_phantom((3.9, 0.0), suite.true_obstacles(w, True, False))
