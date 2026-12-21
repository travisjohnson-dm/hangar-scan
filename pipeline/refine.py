"""Second registration layer: makes overlapping scans agree on the object itself.

All station poses are solved together. Every station keeps its hangar fix as a prior,
because the object alone leaves directions free (scans slide along a fuselage). The
result is used only if overlaps that were held out of the solve agree better.
"""

from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from pipeline.surface import normals_towards

CELL_M = 0.02
GATES_M = (0.03, 0.015, 0.008, 0.004, 0.003, 0.003)
MIN_MATCHES = 300
PAIR_POINTS = 15000
# A pair counts as this many independent points. Matching cells on curved surfaces leaves a
# shared bias of about 0.25 mm that more points don't average out. Trusting a pair beyond
# that lets the bias swing a station several mm in directions the overlap barely holds.
PAIR_WEIGHT = 5
POINT_SIGMA_M = 0.0005
# Stations that agree this well are within the matching's own bias (about 0.25 mm), so
# a better-looking overlap would not mean better poses.
MIN_DISAGREEMENT_M = 0.0006
MIN_IMPROVEMENT = 0.2  # smaller gains in the held-out residual are noise, not better poses


@dataclass(frozen=True)
class Patch:
    """One station's object surface, in the sensor frame."""

    points: np.ndarray
    normals: np.ndarray


@dataclass(frozen=True)
class Refinement:
    poses: list[np.ndarray]
    used: bool
    pairs: int
    before_m: float  # median held-out overlap residual
    after_m: float
    largest_move_m: float
    reason: str


def make_patch(points: np.ndarray) -> Patch:
    """Average points in 2 cm cells (only for matching, never for output)."""
    cell = np.floor(points / CELL_M).astype(np.int64) + (1 << 20)
    key = (cell[:, 0] << 42) | (cell[:, 1] << 21) | cell[:, 2]
    _, group, count = np.unique(key, return_inverse=True, return_counts=True)
    mean = np.column_stack([np.bincount(group, points[:, k]) for k in range(3)]) / count[:, None]
    mean = mean[count >= 3]
    normal, flat = normals_towards(mean, np.zeros(3))
    facing = -np.einsum("ij,ij->i", normal, mean) / np.maximum(np.linalg.norm(mean, axis=1), 1e-9)
    keep = (flat < 0.05) & (facing > 0.4)  # no edges, no grazing hits
    return Patch(mean[keep], normal[keep])


def _match(poses, patches, pairs, trees, picks, gate):
    for i, j in pairs:
        (ri, ti), (rj, tj) = ((poses[k][:3, :3], poses[k][:3, 3]) for k in (i, j))
        lever_i = patches[i].points[picks[i]] @ ri.T
        at = lever_i + ti
        distance, near = trees[j].query((at - tj) @ rj, distance_upper_bound=CELL_M * 1.2, workers=-1)
        found = np.isfinite(distance)
        near = near[found]
        normal = patches[j].normals[near] @ rj.T
        lever_j = patches[j].points[near] @ rj.T
        residual = np.einsum("ij,ij->i", normal, at[found] - lever_j - tj)
        same = np.einsum("ij,ij->i", normal, patches[i].normals[picks[i]][found] @ ri.T) > 0.87
        keep = same & (np.abs(residual) < gate)
        held = (np.flatnonzero(found)[keep] % 4) == 0  # a fixed quarter is never fitted
        yield i, j, lever_i[found][keep], lever_j[keep], normal[keep], residual[keep], held


def refine(poses: list[np.ndarray], patches: list[Patch], sigmas: list[tuple[float, float]]) -> Refinement:
    """sigmas: prior position (m) and rotation (rad) uncertainty of each pose."""
    n = len(poses)
    rng = np.random.default_rng(0)
    picks = [rng.choice(len(p.points), min(PAIR_POINTS, len(p.points)), replace=False) for p in patches]
    trees = [cKDTree(p.points) if len(p.points) else None for p in patches]
    usable = [i for i in range(n) if len(patches[i].points) >= MIN_MATCHES]
    candidates = [(i, j) for i in usable for j in usable if i != j
                  and np.linalg.norm(poses[i][:3, 3] - poses[j][:3, 3]) < 24]
    pairs = [(i, j) for i, j, _, _, _, r, _ in _match(poses, patches, candidates, trees, picks, GATES_M[0])
             if len(r) >= MIN_MATCHES]
    if not pairs:
        return Refinement(poses, False, 0, np.nan, np.nan, 0.0, "no overlapping stations")

    def held_out(current):
        r = [np.abs(r[h]) for *_, r, h in _match(current, patches, pairs, trees, picks, GATES_M[0])]
        return float(np.median(np.concatenate(r)))

    current = [p.copy() for p in poses]
    for gate in GATES_M:
        a, b = np.zeros((6 * n, 6 * n)), np.zeros(6 * n)
        for i, j, li, lj, normal, residual, held in _match(current, patches, pairs, trees, picks, gate):
            fit = ~held
            if fit.sum() < MIN_MATCHES // 2:
                continue
            normal, residual = normal[fit], residual[fit]
            scale = max(2 * np.median(np.abs(residual)), 1e-4)
            weight = 1 / POINT_SIGMA_M**2 / (1 + (residual / scale) ** 2)
            weight *= min(1.0, PAIR_WEIGHT / fit.sum())
            jac = np.hstack([np.cross(li[fit], normal), normal, -np.cross(lj[fit], normal), -normal])
            at = np.r_[6 * i : 6 * i + 6, 6 * j : 6 * j + 6]
            a[np.ix_(at, at)] += (jac * weight[:, None]).T @ jac
            b[at] -= (jac * weight[:, None]).T @ residual
        for k, (move, turn) in enumerate(sigmas):
            prior = np.array([1 / turn**2] * 3 + [1 / move**2] * 3)
            offset = np.r_[Rotation.from_matrix(current[k][:3, :3] @ poses[k][:3, :3].T).as_rotvec(),
                           current[k][:3, 3] - poses[k][:3, 3]]
            at = np.arange(6 * k, 6 * k + 6)
            a[at, at] += prior
            b[at] -= prior * offset
        step = np.linalg.solve(a, b).reshape(n, 6)
        for k in range(n):
            current[k][:3, :3] = Rotation.from_rotvec(step[k, :3]).as_matrix() @ current[k][:3, :3]
            current[k][:3, 3] += step[k, 3:]

    before, after = held_out(poses), held_out(current)
    moves = [np.linalg.norm(c[:3, 3] - p[:3, 3]) for c, p in zip(current, poses)]
    turns = [Rotation.from_matrix(c[:3, :3] @ p[:3, :3].T).magnitude() for c, p in zip(current, poses)]
    too_far = [k for k, (m, r) in enumerate(zip(moves, turns)) if m > 4 * sigmas[k][0] or r > 4 * sigmas[k][1]]
    if before < MIN_DISAGREEMENT_M:
        reason = "stations already agree"
    elif too_far:
        reason = f"{len(too_far)} stations moved further than their hangar fix allows"
    elif after > (1 - MIN_IMPROVEMENT) * before:
        reason = "held-out overlaps did not clearly improve"
    else:
        reason = ""
    return Refinement(current if not reason else poses, not reason, len(pairs), before, after, max(moves), reason)
