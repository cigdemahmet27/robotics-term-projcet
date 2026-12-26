import math

import numpy as np
import pytest

from bump_memory.core import suite
from bump_memory.core.grid import Grid, astar
from bump_memory.core.memory import (INVISIBLE, UNSEEN, VISIBLE, CollisionMemory, MemoryParams,
                                     classify_contact)
from bump_memory.core.reaction import reaction_offset, reaction_weight
from bump_memory.core.voxel_map import VoxelMap3D
from bump_memory import worlds as world_gen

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


# --- 3D voxel map (Egemen's module)
def test_voxel_map_3d_marks_clears_and_slices():
    vm = VoxelMap3D(0, 0, 0, 4, 4, 2.4, res=0.1)
    for _ in range(3):
        vm.integrate([0.5, 2.0, 1.3], [[3.05, 2.0, 1.2]])
    assert vm.occupied[vm.cell([3.05, 2.0, 1.2])]
    assert vm.slice_2d(0.85, 1.55)[vm.cell_2d([3.05, 2.0])]
    for _ in range(6):
        vm.integrate([0.5, 2.0, 1.3], [[3.85, 2.0, 1.2]])
    assert not vm.occupied[vm.cell([3.05, 2.0, 1.2])]


def test_voxel_map_3d_clears_retracted_panel_with_sky_rays():
    vm = VoxelMap3D(0, 0, 0, 8, 4, 2.4, res=0.1)
    sensor = np.array([2.5, 2.0, 1.3])
    # Upward beam hits panel at x=3.5, z=1.55 (inside flight slice)
    for _ in range(5):
        vm.integrate(sensor, np.array([[3.55, 2.0, 1.55]]))
    assert vm.slice_2d(0.85, 1.55)[vm.cell_2d([3.55, 2.0])]
    # Panel retracts: upward beam escapes out open top of room as a free-space sky ray
    sky_end = sensor + np.array([1.05, 0.0, 0.25]) * 5.0
    for _ in range(6):
        vm.integrate(sensor, np.empty((0, 3)), free_xyz=np.array([sky_end]))
    assert not vm.slice_2d(0.85, 1.55)[vm.cell_2d([3.55, 2.0])]


def test_voxel_map_3d_edt_and_gradient():
    vm = VoxelMap3D(0, 0, 0, 4, 4, 2.4, res=0.1)
    vm.logodds[:, :, 30] = 3.0
    d, grad = vm.distance_and_gradient([2.0, 2.0, 1.2])
    assert d == pytest.approx(1.0, abs=0.11) and grad[0] < 0


# --- scenario suite S3 & S4 + SDF generation
def test_s3_and_s4_splits_and_coverage():
    for s, n in (("S3", (10, 4, 6)), ("S4", (15, 15, 15))):
        parts = [suite.worlds(s, k) for k in ("train", "cal", "test")]
        assert tuple(map(len, parts)) == n and len(set(sum(parts, []))) == sum(n)

    for name in suite.worlds("S3", "test"):
        w = suite.spec(name)
        assert w["walls"] == [] and w["panes"] == [] and w["wind"] is not None
        assert w["imu_noise_scale"] == 2.0 and len(w["waypoints"]) >= 4

    for split in ("train", "cal", "test"):
        conds = {(suite.spec(n)["approach"]["speed"], suite.spec(n)["approach"]["angle_deg"])
                 for n in suite.worlds("S4", split)}
        expected = {(v, a) for v in suite.S4_SPEEDS for a in suite.S4_ANGLES}
        assert conds == expected


def test_world_sdf_includes_imu_noise_and_wind_for_s3():
    s1_sdf = world_gen.world("S1-00", camera=False)
    assert "<noise type='gaussian'>" in s1_sdf
    assert "WindEffects" not in s1_sdf

    s3_sdf = world_gen.world("S3-00", camera=False)
    assert "gz-sim-wind-effects-system" in s3_sdf
    assert "<enable_wind>true</enable_wind>" in s3_sdf

    s4_sdf = world_gen.world("S4-02", camera=False)
    assert "glass_0" in s4_sdf

    clean_sdf = world_gen.world("door", camera=False, imu_noise_scale=0.0)
    assert "<bias_mean>" not in clean_sdf
