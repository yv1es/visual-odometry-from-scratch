from collections import defaultdict
from state import S
import cv2
import numpy as np
import parameters as params
import time

from bundle_adjustment import SlidingWindow, optimise
from visualizer import Visualizer


def _track(image_prev, image_curr, points):
    """KLT with a forward-backward consistency check.

    Tracking forwards only, KLT happily reports success for a window that has
    slid onto a different structure. Tracking the result back and keeping only
    the points that land where they started throws those drifted tracks away
    before they can corrupt a landmark.

    points: np.ndarray (2, N)
    returns: tracked points (2, M) and the boolean mask (N,) of survivors
    """
    p0 = points.T.reshape(-1, 1, 2).astype(np.float32)
    klt_args = dict(
        winSize=(params.KLT_WINDOW, params.KLT_WINDOW),
        maxLevel=params.KLT_PYR_LEVELS,
    )
    p1, status_fwd, _ = cv2.calcOpticalFlowPyrLK(
        image_prev, image_curr, p0, None, **klt_args
    )
    p0_back, status_bwd, _ = cv2.calcOpticalFlowPyrLK(
        image_curr, image_prev, p1, None, **klt_args
    )
    fb_error = np.linalg.norm(p0_back.reshape(-1, 2) - p0.reshape(-1, 2), axis=1)
    ok = (
        (status_fwd.reshape(-1) == 1)
        & (status_bwd.reshape(-1) == 1)
        & (fb_error < params.KLT_MAX_FB_ERROR)
    )

    # Points pushed outside the image are tracked onto nothing useful
    h, w = image_curr.shape[:2]
    xy = p1.reshape(-1, 2)
    ok &= (xy[:, 0] >= 0) & (xy[:, 0] < w) & (xy[:, 1] >= 0) & (xy[:, 1] < h)

    return xy[ok].T, ok


def _reprojection_error(K, X_cam, p_obs):
    """Pixel distance between observed points and landmarks given in camera coordinates."""
    with np.errstate(invalid="ignore", divide="ignore"):
        proj = K @ X_cam
        proj = proj[:2] / proj[2]
        err = np.linalg.norm(proj - p_obs, axis=0)
    return np.nan_to_num(err, nan=np.inf, posinf=np.inf)


def process(
    state: S,
    image_curr: np.ndarray,
    image_prev: np.ndarray,
    K: np.ndarray,
    pose_history: list[np.ndarray],
    visualizer: Visualizer | None = None,
    window: SlidingWindow | None = None,
) -> S:
    state.i += 1
    start_time = time.time()
    print(60 * "*")
    print(f"Processing frame {state.i}")
    print(60 * "*")

    print()
    print("......... Localizing camera pose .........")

    # Previous frame tracked keypoints in 2D
    num_keypoints = state.P.shape[1]
    if num_keypoints < params.MIN_LOCALIZATION_K:
        raise AssertionError(
            f"Not enough keypoints to localize: {num_keypoints}/{params.MIN_LOCALIZATION_K}"
        )

    # Use KLT to find point correspondences
    p_prev_all = state.P
    p_curr_klt, status = _track(image_prev, image_curr, state.P)
    p_prev_tracked = p_prev_all[:, status]
    p_curr_klt = p_curr_klt.T
    X_klt = state.X[:, status]
    ids_klt = state.ids[status]
    print(f"KLT found {np.sum(status)} keypoint correspondences")

    # P3P needs at least four correspondences, RANSAC on top of it needs a few
    # more to have anything to vote with
    if X_klt.shape[1] < params.MIN_LOCALIZATION_K:
        raise AssertionError(
            f"Not enough keypoints survived tracking: {X_klt.shape[1]}/{params.MIN_LOCALIZATION_K}"
        )

    # Use PnP RANSAC for camera localization
    print(f"Running PnP RANSAC on {X_klt.shape[1]} keypoints-landmark correspondences")
    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        np.ascontiguousarray(X_klt.T),  # shape: (N_in, 3)
        np.ascontiguousarray(p_curr_klt),
        K,
        distCoeffs=None,
        flags=cv2.SOLVEPNP_P3P,
        reprojectionError=2.0,
        confidence=0.99,
        iterationsCount=params.PNP_RANSAC_ITERATIONS,
    )

    if not success or inliers is None or len(inliers) <= params.MIN_INLIERS:
        n_inliers = 0 if inliers is None else len(inliers)
        raise AssertionError(f"PnP RANSAC failed! Maybe not enough inliers ({n_inliers})")

    inliers = inliers.flatten()

    # RANSAC only ever fits a minimal 3-point sample. Refine the winning pose
    # against every inlier so the trajectory does not inherit the noise of
    # whichever three points happened to win the vote.
    rvec, tvec = cv2.solvePnPRefineLM(
        np.ascontiguousarray(X_klt[:, inliers].T),
        np.ascontiguousarray(p_curr_klt[inliers]),
        K,
        None,
        rvec,
        tvec,
    )

    R, _ = cv2.Rodrigues(rvec)
    pose_curr = np.zeros((3, 4))
    pose_curr[:3, :3] = R
    pose_curr[:3, 3] = tvec.flatten()
    pose_history.append(pose_curr)

    # Filter out outliers in state
    p1_inliers = p_curr_klt[inliers]
    X_inliers = X_klt[:, inliers]
    state.P = p1_inliers.T
    state.X = X_inliers
    state.ids = ids_klt[inliers]

    # Where the surviving keypoints came from, for the visualizer's tracks
    flow = (p_prev_tracked[:, inliers], p1_inliers.T)
    inlier_ratio = len(inliers) / max(X_klt.shape[1], 1)

    print()
    print(f"Found pose with {len(inliers)} inliers\n{pose_curr}")

    print()
    print("......... Triangulating new landmarks .........")

    if state.C.shape[1] > 0:
        # Find candidate correspondences using KLT
        c_curr_klt, status_klt = _track(image_prev, image_curr, state.C)
        c_prev_klt = state.C[:, status_klt].T
        c_curr_klt = c_curr_klt.T
        F_klt = state.F[:, status_klt]
        Tau_klt = state.Tau[:, status_klt]
        print(
            f"KLT found {np.sum(status_klt)} out of {state.C.shape[1]} candidate correspondences"
        )

        # Compute angles between triangulation rays
        R_end = pose_curr[:, :3]
        t_end = pose_curr[:, 3]
        K_inv = np.linalg.inv(K)
        angles = []
        for i_cand in range(c_curr_klt.shape[0]):
            # The pose from which the candidate was created
            M_start = Tau_klt[:, i_cand].reshape(3, 4)
            R_start = M_start[:, :3]
            t_start = M_start[:, 3]

            x_start, y_start = F_klt[0, i_cand], F_klt[1, i_cand]

            d_start_cam = K_inv @ np.array([x_start, y_start, 1.0], dtype=np.float32)
            d_start_world = R_start.T @ d_start_cam

            x_end, y_end = c_curr_klt[i_cand, 0], c_curr_klt[i_cand, 1]

            d_end_cam = K_inv @ np.array([x_end, y_end, 1.0], dtype=np.float32)
            d_end_world = R_end.T @ d_end_cam

            d_start_world_norm = d_start_world / np.linalg.norm(d_start_world)
            d_end_world_norm = d_end_world / np.linalg.norm(d_end_world)

            dot_product = np.dot(d_start_world_norm, d_end_world_norm)
            dot_product = np.clip(dot_product, -1.0, 1.0)
            angle = np.arccos(dot_product)

            angles.append(angle)
        angles = np.array(angles)

        # Triangulate points with angle above threshold
        to_triangulate = np.where(angles > params.TRIANGULATION_ANGLE_THRESHOLD)[0]
        print(
            f"{len(to_triangulate)} candidates have large enough angle for triangulation "
            f"(threshold={params.TRIANGULATION_ANGLE_THRESHOLD} rad)"
        )
        if len(to_triangulate) > 0:
            M_end = K @ pose_curr

            # Group together candidates which share the same starting pose
            pose_dict = defaultdict(list)
            for idx in to_triangulate:
                pose_key = tuple(Tau_klt[:, idx])
                pose_dict[pose_key].append(idx)

            # Triangulate candidates which have the same M_start together and append to state
            n_kept = 0
            for pose_key, group_idx in pose_dict.items():
                pose_start = np.array(pose_key).reshape(3, 4)
                R_start = pose_start[:, :3]
                t_start = pose_start[:, 3]
                M_start = K @ pose_start
                c_start_group = F_klt[:, group_idx]  # shape (2, N)
                c_curr_group = c_curr_klt[group_idx].T  # shape (2, N)

                X_new_h = cv2.triangulatePoints(
                    M_start, M_end, c_start_group, c_curr_group
                )
                # Rays that are still almost parallel give w ~ 0, i.e. a point at
                # infinity. Dividing by it produces inf/nan landmarks that poison
                # the next PnP, so drop those columns instead.
                w = X_new_h[3, :]
                finite = np.abs(w) > 1e-9
                X_new = np.full((3, X_new_h.shape[1]), np.nan)
                X_new[:, finite] = X_new_h[:3, finite] / w[finite]

                # Check the points are in front of both cameras
                C1 = R_start @ X_new + t_start.reshape(3, 1)
                C2 = R_end @ X_new + t_end.reshape(3, 1)
                mask_ok = finite & (C1[2, :] > 0) & (C2[2, :] > 0)

                # Reject landmarks that are absurdly far away. Their depth is
                # essentially unconstrained by a small baseline, and they drag
                # the pose estimate around.
                mask_ok &= C2[2, :] < params.MAX_LANDMARK_DEPTH

                # Finally, keep only landmarks that actually reproject onto the
                # two observations that created them.
                mask_ok &= _reprojection_error(K, C1, c_start_group) < params.MAX_REPROJECTION_ERROR
                mask_ok &= _reprojection_error(K, C2, c_curr_group) < params.MAX_REPROJECTION_ERROR

                X_new = X_new[:, mask_ok]
                c_curr_group_filtered = c_curr_group[:, mask_ok]
                n_kept += int(mask_ok.sum())

                # Append to state, each new landmark with an id of its own
                n_new = X_new.shape[1]
                state.P = np.hstack((state.P, c_curr_group_filtered))
                state.X = np.hstack((state.X, X_new))
                state.ids = np.concatenate(
                    (state.ids, np.arange(state.next_id, state.next_id + n_new))
                )
                state.next_id += n_new

            print(f"{n_kept} of them passed the triangulation checks")

            # Remove triangulated candidates from the 'C/F/Tau' sets
            mask_keep = np.ones(len(c_prev_klt), dtype=bool)
            mask_keep[to_triangulate] = False
            c_prev_klt = c_prev_klt[mask_keep]
            c_curr_klt = c_curr_klt[mask_keep]
            F_klt = F_klt[:, mask_keep]
            Tau_klt = Tau_klt[:, mask_keep]

        # Keep successfully tracked but not-yet-triangulated candidates
        state.C = c_curr_klt.T
        state.F = F_klt
        state.Tau = Tau_klt

    print()
    print("......... Adding fresh candidates .........")

    if state.C.shape[1] < params.MAX_CANDIDATES:
        # Detect new features (Shi-Tomasi)
        corners = cv2.goodFeaturesToTrack(
            image_curr,
            maxCorners=3000,
            qualityLevel=0.01,
            minDistance=10.0,
        )
        if corners is not None:
            corners = corners.reshape(-1, 2)
            print(f"Detected {len(corners)} potential candidates")
        else:
            print("No corners detected")

        # Filter out corners that are too close to existing points
        if corners is not None and len(corners) > 0:
            # Compare against the tracked keypoints as well, not just the
            # candidates: right after bootstrapping C is empty while P is not,
            # and skipping the check there seeded a duplicate candidate on top
            # of every keypoint we were already tracking.
            existing_points = np.hstack([state.P, state.C]).T
            if existing_points.shape[0] > 0:
                dist_matrix = np.linalg.norm(
                    corners[:, None, :] - existing_points[None, :, :], axis=2
                )
                valid_mask = np.all(dist_matrix > params.MIN_CANDIDATE_DISTANCE, axis=1)
                distinct_corners = corners[valid_mask]
            else:
                distinct_corners = corners

            if distinct_corners.size > 0:
                print(f"Detected {len(distinct_corners)} viable fresh candidates")
                distinct_corners = distinct_corners[
                    : params.MAX_CANDIDATES - state.C.shape[1]
                ]
                print(f"Adding {len(distinct_corners)} fresh candidates")

                new_candidate_poses = np.tile(
                    pose_curr.flatten()[:, None], (1, distinct_corners.shape[0])
                )
                state.C = np.hstack((state.C, distinct_corners.T))
                state.F = np.hstack((state.F, distinct_corners.T))
                state.Tau = np.hstack((state.Tau, new_candidate_poses))
    else:
        print("Already tracking enough candidates")

    print()
    print("......... State .........")
    print(f"Currently tracking {state.P.shape[1]} keypoints")
    print(f"Currently tracking {state.C.shape[1]} candidates")

    if window is not None:
        window.add(len(pose_history) - 1, state.ids, state.P)
        if state.i % params.BA_EVERY == 0:
            print()
            print("......... Bundle adjustment .........")
            refined = optimise(window, state, pose_history, K)
            print(f"Refined {refined} landmarks over the last keyframes")

    # FPS of the pipeline itself, measured before the optional rendering
    elapsed_time = time.time() - start_time
    fps = 1 / max(elapsed_time, 1e-9)

    # Optional: visualize results
    if visualizer is not None:
        visualizer.update(
            state,
            image_curr,
            pose_history,
            flow=flow,
            inlier_ratio=inlier_ratio,
            fps=fps,
        )

    print()
    print(f"FPS: {fps:.1f}")
    print()
    print()

    return state
