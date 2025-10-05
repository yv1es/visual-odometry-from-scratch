"""Sliding-window bundle adjustment.

Frame-to-frame VO only ever looks one step back: every pose is solved from
landmarks that were themselves triangulated from a short baseline, so a small
depth bias feeds straight into the next pose and compounds. This module keeps
the observations of the last few keyframes around and re-optimises those poses
and the landmarks they share together, which is the standard way to slow that
compounding down.

It is not loop closure: without revisiting a place there is nothing to pin the
scale to, so the drift is reduced rather than removed.
"""

from collections import deque

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

import parameters as params


class SlidingWindow:
    """The observations of the most recent frames, newest last."""

    def __init__(self, capacity):
        self.frames = deque(maxlen=capacity)

    def add(self, pose_index, ids, points):
        """Record one frame: where its pose lives in pose_history, which
        landmarks it saw (stable ids) and where it saw them (2, K)."""
        self.frames.append(
            {
                "pose_index": pose_index,
                "ids": np.asarray(ids).copy(),
                "points": np.asarray(points).copy(),
            }
        )

    def recent(self, count):
        """The last n frames, oldest first.

        Consecutive frames, not every n-th: the trajectory contains every pose,
        so optimising a subset would leave the poses between them where they
        were and the path would come out kinked.
        """
        return list(self.frames)[-count:]


def _rotate(rvecs, points):
    """Rodrigues rotation of one point per row by one rotation vector per row."""
    theta = np.linalg.norm(rvecs, axis=1)[:, None]
    safe = np.where(theta < 1e-12, 1.0, theta)
    k = rvecs / safe
    cos, sin = np.cos(theta), np.sin(theta)
    dot = np.sum(k * points, axis=1)[:, None]
    rotated = points * cos + np.cross(k, points) * sin + k * dot * (1 - cos)
    # For a zero rotation the formula above is 0/0; fall back to the point
    return np.where(theta < 1e-12, points, rotated)


def _residuals(x, fixed_rt, n_free, n_points, K, pose_idx, point_idx, observations):
    poses = np.vstack([fixed_rt, x[: n_free * 6].reshape(-1, 6)])
    points = x[n_free * 6 :].reshape(-1, 3)

    cam = _rotate(poses[pose_idx, :3], points[point_idx]) + poses[pose_idx, 3:]
    z = np.where(np.abs(cam[:, 2]) < 1e-6, 1e-6, cam[:, 2])
    u = K[0, 0] * cam[:, 0] / z + K[0, 2]
    v = K[1, 1] * cam[:, 1] / z + K[1, 2]
    return np.concatenate([u - observations[:, 0], v - observations[:, 1]])


def _sparsity(n_obs, n_free, n_points, pose_idx, point_idx, n_fixed):
    """Which unknown each residual actually touches, so least_squares does not
    probe a dense Jacobian of thousands of columns."""
    A = lil_matrix((2 * n_obs, n_free * 6 + n_points * 3), dtype=int)
    rows = np.arange(n_obs)
    free = pose_idx - n_fixed
    for j in range(6):
        movable = free >= 0
        A[rows[movable], free[movable] * 6 + j] = 1
        A[rows[movable] + n_obs, free[movable] * 6 + j] = 1
    for j in range(3):
        A[rows, n_free * 6 + point_idx * 3 + j] = 1
        A[rows + n_obs, n_free * 6 + point_idx * 3 + j] = 1
    return A


def optimise(window, state, pose_history, K):
    """Refine the window's poses and the landmarks they share.

    The oldest keyframes are held fixed. That anchors the window to the
    trajectory already estimated and, with more than one of them fixed, pins
    the scale too -- otherwise bundle adjustment is free to shrink the whole
    window and would happily do so.

    Returns the number of landmarks that were refined, or 0 if there was not
    enough overlap to be worth solving.
    """
    keyframes = window.recent(params.BA_WINDOW)
    if len(keyframes) <= params.BA_FIXED_KEYFRAMES + 1:
        return 0

    # Only landmarks the pipeline still holds can be written back, so restrict
    # the problem to those.
    live = {int(i): col for col, i in enumerate(state.ids)}

    seen = {}
    for frame_no, frame in enumerate(keyframes):
        for col, lid in enumerate(frame["ids"]):
            lid = int(lid)
            if lid in live:
                seen.setdefault(lid, []).append((frame_no, frame["points"][:, col]))

    landmark_ids = [
        lid for lid, obs in seen.items() if len(obs) >= params.BA_MIN_OBSERVATIONS
    ]
    if len(landmark_ids) < 12:
        return 0

    # The solve grows with the number of landmarks and most of them say the
    # same thing, so keep the best-observed ones and leave the rest alone.
    if len(landmark_ids) > params.BA_MAX_LANDMARKS:
        landmark_ids.sort(key=lambda lid: -len(seen[lid]))
        landmark_ids = landmark_ids[: params.BA_MAX_LANDMARKS]

    pose_idx, point_idx, observations = [], [], []
    for point_no, lid in enumerate(landmark_ids):
        for frame_no, uv in seen[lid]:
            pose_idx.append(frame_no)
            point_idx.append(point_no)
            observations.append(uv)
    pose_idx = np.asarray(pose_idx)
    point_idx = np.asarray(point_idx)
    observations = np.asarray(observations, dtype=float)

    rt = []
    for frame in keyframes:
        pose = pose_history[frame["pose_index"]]
        rt.append(np.concatenate([_as_rvec(pose[:3, :3]), pose[:3, 3]]))
    rt = np.asarray(rt)

    n_fixed = params.BA_FIXED_KEYFRAMES
    n_free = len(keyframes) - n_fixed
    points0 = np.asarray([state.X[:, live[lid]] for lid in landmark_ids], dtype=float)

    x0 = np.concatenate([rt[n_fixed:].ravel(), points0.ravel()])
    sparsity = _sparsity(
        len(pose_idx), n_free, len(landmark_ids), pose_idx, point_idx, n_fixed
    )

    cost_before = _huber_cost(
        _residuals(
            x0, rt[:n_fixed], n_free, len(landmark_ids), K,
            pose_idx, point_idx, observations,
        )
    )

    result = least_squares(
        _residuals,
        x0,
        jac_sparsity=sparsity,
        method="trf",
        loss="huber",
        f_scale=2.0,
        max_nfev=params.BA_MAX_ITERATIONS,
        x_scale="jac",
        args=(
            rt[:n_fixed],
            n_free,
            len(landmark_ids),
            K,
            pose_idx,
            point_idx,
            observations,
        ),
    )

    poses_new = result.x[: n_free * 6].reshape(-1, 6)
    points_new = result.x[n_free * 6 :].reshape(-1, 3)
    if not np.all(np.isfinite(poses_new)) or not np.all(np.isfinite(points_new)):
        return 0
    if result.cost > cost_before:
        return 0

    # A window that has been stretched or collapsed is a solver that ran away,
    # not a better estimate: scale is only weakly observable here, so refuse a
    # result that changes how far the camera travelled across the window.
    before = _path_length(rt)
    after = _path_length(np.vstack([rt[:n_fixed], poses_new]))
    if before > 1e-9 and not (0.8 < after / before < 1.25):
        return 0

    for offset, frame in enumerate(keyframes[n_fixed:]):
        pose = pose_history[frame["pose_index"]]
        pose[:3, :3] = _as_matrix(poses_new[offset, :3])
        pose[:3, 3] = poses_new[offset, 3:]

    refined = np.zeros(state.X.shape[1], dtype=bool)
    for point_no, lid in enumerate(landmark_ids):
        state.X[:, live[lid]] = points_new[point_no]
        refined[live[lid]] = True

    # The landmarks that stayed out of the solve were triangulated against the
    # old poses, so moving the camera without moving them would make the map
    # disagree with the image and the next P3P would throw them out. Carry them
    # along with the newest camera instead: that leaves their projection in the
    # current frame exactly where it was.
    _carry_along(state, refined, rt[-1], poses_new[-1])

    return len(landmark_ids)


def _carry_along(state, refined, rt_old, rt_new):
    """Apply the newest camera's correction to the landmarks bundle adjustment
    did not touch, so the whole map stays consistent with that camera."""
    rest = ~refined
    if not np.any(rest):
        return
    R_old, t_old = _as_matrix(rt_old[:3]), rt_old[3:]
    R_new, t_new = _as_matrix(rt_new[:3]), rt_new[3:]
    camera = R_old @ state.X[:, rest] + t_old[:, None]
    state.X[:, rest] = R_new.T @ (camera - t_new[:, None])


def _huber_cost(residuals, f_scale=2.0):
    """The same robust cost least_squares reports, so the two are comparable."""
    z = (residuals / f_scale) ** 2
    rho = np.where(z <= 1, z, 2 * np.sqrt(z) - 1)
    return 0.5 * f_scale ** 2 * np.sum(rho)


def _centre(rt_row):
    return -_as_matrix(rt_row[:3]).T @ rt_row[3:]


def _path_length(rt):
    centres = np.array([_centre(row) for row in rt])
    return np.linalg.norm(np.diff(centres, axis=0), axis=1).sum()


def _as_rvec(R):
    return cv2.Rodrigues(R)[0].ravel()


def _as_matrix(rvec):
    return cv2.Rodrigues(np.asarray(rvec, dtype=float))[0]
