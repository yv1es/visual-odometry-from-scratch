"""Live dashboard for the VO pipeline.

Four panels on one canvas: the current camera frame with its tracked keypoints
and recent tracks, the trajectory seen from above with the landmark cloud, a
rolling count of what the pipeline is tracking, and a zoomed local view.
"""

import os

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
from matplotlib.colors import LinearSegmentedColormap, to_rgb
from matplotlib.ticker import MaxNLocator
import matplotlib.patheffects as path_effects


# ----------------------------------------------------------------------------
# Palette
# ----------------------------------------------------------------------------

BG = "#f6f5f2"  # warm off-white page
INK = "#15181c"  # near-black, primary text
INK_2 = "#5f6771"  # secondary grey
INK_3 = "#868e97"  # faint grey

RED = "#a0442c"  # brick: the camera and what it localises against
BLUE = "#2b5b86"  # slate: candidates waiting to be triangulated


def _mix(a, b, t):
    """Blend hex colour a towards b by t, returned as an rgb tuple."""
    ca, cb = np.array(to_rgb(a)), np.array(to_rgb(b))
    return tuple((1 - t) * ca + t * cb)


RULE = _mix(INK_3, BG, 0.68)  # hairline rules and panel borders
GRID = _mix(INK_3, BG, 0.80)  # even fainter: gridlines

# Grey ramp for the camera image, warmed so it sits on the page instead of
# punching a cold hole in it.
IMAGE_CMAP = LinearSegmentedColormap.from_list(
    "warm_grey", [_mix(INK, "#241f1a", 0.4), "#7f7a73", "#dcd8d0"]
)

MONO = ["DejaVu Sans Mono", "monospace"]

# Panel geometry, in pixels on a 1440 x 760 canvas
FIG_W, FIG_H = 1440, 760
DPI = 100
MARGIN = 30
HEADER_H = 50
TITLE_H = 26  # clearance above each panel for its title
GAP = 30
LEFT_W = 946
RIGHT_W = FIG_W - 2 * MARGIN - LEFT_W - 44

TRACK_LENGTH = 6  # how many past positions a keypoint track remembers
COUNT_WINDOW = 200  # frames shown in the rolling count panel
LOCAL_POSES = 60  # poses shown in the local view


class Visualizer:
    def __init__(self, dataset_name="", save_dir=None, range_threshold=2.0):
        self.dataset_name = dataset_name
        self.save_dir = save_dir
        self.range_threshold = range_threshold
        if save_dir is not None:
            os.makedirs(save_dir, exist_ok=True)

        self.frame_numbers = []
        self.keypoint_counts = []
        self.candidate_counts = []
        self.cloud = []  # landmarks seen so far, for the top-down map
        self.tracks = {}  # rounded keypoint position -> list of past positions
        self.n_saved = 0

        self.fig = plt.figure(figsize=(FIG_W / DPI, FIG_H / DPI), dpi=DPI)
        self.fig.patch.set_facecolor(BG)
        self._axes_built = False
        self._header_artists = []

        if save_dir is None:
            plt.ion()
            plt.show(block=False)

    # ------------------------------------------------------------------
    # Layout
    # ------------------------------------------------------------------

    def _rect(self, x, y, w, h):
        """Pixel rectangle (origin bottom-left) as a matplotlib axes rect."""
        return [x / FIG_W, y / FIG_H, w / FIG_W, h / FIG_H]

    def _build_axes(self, image_shape):
        img_h, img_w = image_shape[:2]
        self.rule_y = FIG_H - MARGIN - HEADER_H
        content_top = self.rule_y - TITLE_H
        content_bottom = MARGIN + 34  # room for tick labels under the charts

        # Left column: the camera frame keeps the image's own aspect ratio, the
        # rolling counts take whatever is left below it.
        frame_h = min(LEFT_W * img_h / img_w, (content_top - content_bottom) * 0.62)
        frame_w = frame_h * img_w / img_h
        frame_x = MARGIN + (LEFT_W - frame_w) / 2

        self.ax_img = self.fig.add_axes(
            self._rect(frame_x, content_top - frame_h, frame_w, frame_h)
        )
        counts_top = content_top - frame_h - GAP - TITLE_H
        self.ax_counts = self.fig.add_axes(
            self._rect(MARGIN + 16, content_bottom, LEFT_W - 16, counts_top - content_bottom)
        )

        # Right column: global trajectory above, zoomed local view below.
        right_x = MARGIN + LEFT_W + 44
        split = content_bottom + (content_top - content_bottom) * 0.44
        self.ax_traj = self.fig.add_axes(
            self._rect(right_x, split + TITLE_H, RIGHT_W, content_top - split - TITLE_H)
        )
        self.ax_local = self.fig.add_axes(
            self._rect(right_x, content_bottom + 16, RIGHT_W, split - content_bottom - 20)
        )

        for ax in (self.ax_img, self.ax_counts, self.ax_traj, self.ax_local):
            ax.set_facecolor(BG)

        self._axes_built = True

    # ------------------------------------------------------------------
    # Small shared pieces
    # ------------------------------------------------------------------

    def _style_axes(self, ax, show_bottom=True, show_left=True):
        """Strip matplotlib's chrome down to two hairlines."""
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side, shown in (("bottom", show_bottom), ("left", show_left)):
            ax.spines[side].set_visible(shown)
            ax.spines[side].set_linewidth(0.8)
            ax.spines[side].set_color(RULE)
        ax.tick_params(
            length=0,
            pad=6,
            colors=INK_3,
            labelsize=8,
        )
        for label in ax.get_xticklabels() + ax.get_yticklabels():
            label.set_fontfamily(MONO)
            label.set_color(INK_3)

    def _panel_key(self, ax, entries):
        """Dot + label pairs in the title row, so colour is never the only cue."""
        dx = 0
        for label, colour in reversed(entries):
            ax.annotate(
                label.upper(), xy=(1, 1), xycoords="axes fraction",
                xytext=(dx, 11), textcoords="offset points",
                va="bottom", ha="right", family=MONO, fontsize=7.5, color=INK_2,
            )
            dx -= len(label) * 5.4 + 6
            ax.annotate(
                "\u25cf", xy=(1, 1), xycoords="axes fraction",
                xytext=(dx, 11), textcoords="offset points",
                va="bottom", ha="right", family=MONO, fontsize=7, color=colour,
            )
            dx -= 20

    def _panel_title(self, ax, text, note=None):
        ax.annotate(
            text.upper(),
            xy=(0, 1),
            xycoords="axes fraction",
            xytext=(0, 11),
            textcoords="offset points",
            va="bottom",
            ha="left",
            family=MONO,
            fontsize=8.5,
            color=INK,
        )
        if note:
            ax.annotate(
                note.upper(),
                xy=(1, 1),
                xycoords="axes fraction",
                xytext=(0, 11),
                textcoords="offset points",
                va="bottom",
                ha="right",
                family=MONO,
                fontsize=7.5,
                color=INK_3,
            )

    def _draw_header(self, state, inlier_ratio, fps):
        for artist in self._header_artists:
            try:
                artist.remove()
            except (ValueError, NotImplementedError):
                pass
        self._header_artists = []

        def add(artist):
            self._header_artists.append(artist)

        x0 = MARGIN / FIG_W
        x1 = 1 - MARGIN / FIG_W
        top = 1 - MARGIN / FIG_H

        add(
            self.fig.text(
                x0,
                top,
                "M O N O C U L A R   V I S U A L   O D O M E T R Y",
                va="top",
                ha="left",
                family=MONO,
                fontsize=12,
                color=INK,
            )
        )
        subtitle = "shi-tomasi corners \u00b7 klt tracking \u00b7 p3p ransac"
        if self.dataset_name:
            subtitle = f"{self.dataset_name.lower()} \u00b7 " + subtitle
        add(
            self.fig.text(
                x0,
                top - 26 / FIG_H,
                subtitle,
                va="top",
                ha="left",
                family=MONO,
                fontsize=8.5,
                color=INK_2,
            )
        )

        stats = [("frame", f"{state.i:04d}"), ("landmarks", f"{state.P.shape[1]}")]
        stats.append(("candidates", f"{state.C.shape[1]}"))
        if inlier_ratio is not None:
            stats.append(("inliers", f"{100 * inlier_ratio:.0f}%"))
        if fps is not None:
            stats.append(("fps", f"{fps:.0f}"))

        step = 104 / FIG_W
        for i, (label, value) in enumerate(reversed(stats)):
            x = x1 - i * step
            add(
                self.fig.text(
                    x, top, label.upper(), va="top", ha="right",
                    family=MONO, fontsize=7, color=INK_3,
                )
            )
            add(
                self.fig.text(
                    x, top - 14 / FIG_H, value, va="top", ha="right",
                    family=MONO, fontsize=14, color=INK,
                )
            )

        # Hairline under the header
        yr = self.rule_y / FIG_H
        line = plt.Line2D([x0, x1], [yr, yr], color=RULE, linewidth=0.8)
        line.set_figure(self.fig)
        self.fig.lines.append(line)
        add(line)

    # ------------------------------------------------------------------
    # Panels
    # ------------------------------------------------------------------

    def _update_tracks(self, P):
        """Extend each keypoint's short trail by its new position."""
        new_tracks = {}
        for x, y in P.T:
            key = (round(float(x), 1), round(float(y), 1))
            trail = self.tracks.get(key, [])
            trail = trail[-(TRACK_LENGTH - 1) :] + [(float(x), float(y))]
            new_tracks[key] = trail
        self.tracks = new_tracks
        return [t for t in new_tracks.values() if len(t) > 1]

    def _draw_frame(self, state, image_curr, flow):
        ax = self.ax_img
        ax.cla()
        ax.set_facecolor(BG)
        # KITTI frames are low contrast; stretch them so the scene reads
        lo, hi = np.percentile(image_curr, [1.0, 99.5])
        if hi - lo < 20:
            lo, hi = 0, 255
        # Only go halfway to the stretched range, so bright skies keep some tone
        lo, hi = lo / 2, (hi + 255) / 2
        ax.imshow(image_curr, cmap=IMAGE_CMAP, vmin=lo, vmax=hi, interpolation="bilinear")

        if flow is not None:
            # Carry each trail over from where the keypoint was to where it was
            # tracked to, so a track really follows one feature.
            prev_xy, curr_xy = flow
            carried = {}
            for (px, py), (cx, cy) in zip(prev_xy.T, curr_xy.T):
                key_prev = (round(float(px), 1), round(float(py), 1))
                trail = self.tracks.get(key_prev, [(float(px), float(py))])
                trail = trail[-(TRACK_LENGTH - 1) :] + [(float(cx), float(cy))]
                carried[(round(float(cx), 1), round(float(cy), 1))] = trail
            self.tracks = carried
            segments = [t for t in carried.values() if len(t) > 1]
        else:
            segments = self._update_tracks(state.P)

        if segments:
            ax.add_collection(
                LineCollection(segments, colors=[RED], linewidths=0.9, alpha=0.5)
            )

        if state.C.shape[1] > 0:
            ax.scatter(
                state.C[0],
                state.C[1],
                s=5,
                c=[BLUE],
                alpha=0.55,
                linewidths=0,
                zorder=3,
            )
        if state.P.shape[1] > 0:
            ax.scatter(
                state.P[0],
                state.P[1],
                s=9,
                c=[RED],
                alpha=0.95,
                linewidths=0,
                zorder=4,
            )

        h, w = image_curr.shape[:2]
        ax.set_xlim(0, w)
        ax.set_ylim(h, 0)
        ax.set_xticks([])
        ax.set_yticks([])
        for side in ax.spines:
            ax.spines[side].set_visible(True)
            ax.spines[side].set_linewidth(0.8)
            ax.spines[side].set_color(RULE)

        self._panel_title(ax, "camera")
        self._panel_key(ax, [("tracked", RED), ("candidate", BLUE)])

    def _draw_counts(self, state):
        ax = self.ax_counts
        ax.cla()
        ax.set_facecolor(BG)

        self.frame_numbers.append(state.i)
        self.keypoint_counts.append(state.P.shape[1])
        self.candidate_counts.append(state.C.shape[1])
        kp = self.keypoint_counts[-COUNT_WINDOW:]
        cd = self.candidate_counts[-COUNT_WINDOW:]
        x = np.array(self.frame_numbers[-COUNT_WINDOW:])

        top = max(max(kp), max(cd), 10) * 1.22
        ax.set_ylim(0, top)
        ax.set_xlim(x[0], max(x[0] + COUNT_WINDOW - 1, x[-1]))

        ax.grid(axis="y", color=GRID, linewidth=0.8, linestyle="-")
        ax.set_axisbelow(True)

        for values, colour in ((cd, BLUE), (kp, RED)):
            ax.fill_between(x, values, color=colour, alpha=0.08, linewidth=0)
            ax.plot(x, values, color=colour, linewidth=1.6, solid_capstyle="round")

        # Direct end labels instead of a legend box. Nudge them apart (never
        # onto each other) when the two series end close together.
        gap = abs(kp[-1] - cd[-1]) / top
        offsets = {"tracked": 10, "candidates": 10}
        if gap < 0.09:
            lower = "tracked" if kp[-1] <= cd[-1] else "candidates"
            offsets[lower] = -10
        for values, colour, label in ((kp, RED, "tracked"), (cd, BLUE, "candidates")):
            ax.scatter(
                [x[-1]], [values[-1]], s=22, c=[colour], linewidths=1.6,
                edgecolors=[BG], zorder=5,
            )
            ann = ax.annotate(
                f"{label.upper()}  {values[-1]}",
                xy=(x[-1], values[-1]),
                xytext=(-12, offsets[label]),
                textcoords="offset points",
                ha="right",
                va="bottom" if offsets[label] > 0 else "top",
                family=MONO,
                fontsize=8,
                color=INK,
                zorder=6,
            )
            ann.set_path_effects(
                [path_effects.withStroke(linewidth=3.0, foreground=BG)]
            )

        self._style_axes(ax)
        ax.yaxis.set_major_locator(MaxNLocator(4, integer=True, steps=[1, 2, 5, 10]))
        ax.xaxis.set_major_locator(MaxNLocator(6, integer=True, steps=[1, 2, 5, 10]))
        self._panel_title(ax, "landmarks in play", f"last {COUNT_WINDOW} frames")

    def _map_frame(self, ax, span):
        """Hairline box, faint grid and a scale bar: no ticks on the map panels."""
        ax.set_xticks([])
        ax.set_yticks([])
        for side in ax.spines:
            ax.spines[side].set_visible(True)
            ax.spines[side].set_linewidth(0.8)
            ax.spines[side].set_color(RULE)

        # Round the bar down to 1/2/5 x 10^n so the number stays readable
        raw = span * 0.22
        mag = 10 ** np.floor(np.log10(max(raw, 1e-9)))
        step = next((m * mag for m in (5, 2, 1) if m * mag <= raw), mag)
        frac = step / span

        x0, y0 = 0.055, 0.075
        # Opaque backing so the bar stays readable wherever the path runs
        ax.add_patch(
            Rectangle(
                (x0 - 0.03, y0 - 0.045), frac + 0.06, 0.155,
                transform=ax.transAxes, facecolor=BG, edgecolor="none", zorder=8,
            )
        )
        ax.plot(
            [x0, x0 + frac], [y0, y0], transform=ax.transAxes,
            color=INK_2, linewidth=1.1, solid_capstyle="butt", zorder=10,
        )
        for xt in (x0, x0 + frac):
            ax.plot(
                [xt, xt], [y0 - 0.018, y0 + 0.018], transform=ax.transAxes,
                color=INK_2, linewidth=1.1, zorder=10,
            )
        label = f"{step:g}" if step >= 1 else f"{step:.2g}"
        ax.annotate(
            f"{label} u", xy=(x0 + frac / 2, y0 + 0.028), xycoords="axes fraction",
            ha="center", va="bottom", family=MONO, fontsize=7, color=INK_2, zorder=10,
        )

    def _camera_centres(self, pose_history):
        centres, headings = [], []
        for pose in pose_history:
            R, t = pose[:3, :3], pose[:3, 3]
            c = -R.T @ t
            centres.append([c[0], c[2]])
            forward = R[2, :]  # camera viewing direction in world coordinates
            headings.append(np.arctan2(forward[2], forward[0]))
        return np.array(centres).reshape(-1, 2), headings

    def _draw_camera_marker(self, ax, position, heading, size):
        """A small wedge pointing where the camera is looking."""
        o = np.array([np.cos(heading), np.sin(heading)])
        perp = np.array([-o[1], o[0]])
        tip = np.asarray(position, dtype=float)
        base = tip + o * size
        poly = np.array(
            [tip, base + perp * size * 0.52, base - perp * size * 0.52, tip]
        )
        ax.fill(poly[:, 0], poly[:, 1], color=RED, alpha=0.18, zorder=6, linewidth=0)
        ax.plot(poly[:, 0], poly[:, 1], color=RED, linewidth=1.1, zorder=7)
        ax.scatter(
            [tip[0]], [tip[1]], s=26, c=[RED], edgecolors=[BG], linewidths=1.6, zorder=8
        )

    def _draw_trajectory(self, state, pose_history):
        ax = self.ax_traj
        ax.cla()
        ax.set_facecolor(BG)
        self._panel_title(ax, "map")
        self._panel_key(ax, [("path", RED), ("landmarks", BLUE)])

        centres, headings = self._camera_centres(pose_history)
        if len(centres) == 0:
            return

        # Keep the landmarks seen so far so the map builds up instead of
        # showing only the handful visible in this one frame.
        landmarks = state.X[[0, 2], :]
        if landmarks.shape[1] > 0:
            self.cloud.append(landmarks[:, ::3].T)
            if len(self.cloud) > 400:
                self.cloud = self.cloud[-400:]

        cloud = np.vstack(self.cloud).T if self.cloud else np.empty((2, 0))
        if cloud.shape[1] > 0:
            # A few wild landmarks would otherwise set the whole frame, so clip
            # the cloud to a robust range around the path.
            keep = np.ones(cloud.shape[1], dtype=bool)
            for row in (0, 1):
                lo, hi = np.percentile(cloud[row], [2, 98])
                span_r = max(hi - lo, 1e-6)
                keep &= (cloud[row] > lo - 0.5 * span_r) & (cloud[row] < hi + 0.5 * span_r)
            cloud = cloud[:, keep]
            ax.scatter(
                cloud[0], cloud[1], s=1.3, c=[BLUE], alpha=0.22, linewidths=0, zorder=2
            )

        ax.plot(
            centres[:, 0],
            centres[:, 1],
            color=RED,
            linewidth=1.5,
            solid_capstyle="round",
            solid_joinstyle="round",
            zorder=5,
        )

        pts = [centres]
        if cloud.shape[1] > 0:
            pts.append(cloud.T)
        allp = np.vstack(pts)
        lo = allp.min(axis=0)
        hi = allp.max(axis=0)
        span = max((hi - lo).max(), 1e-6) * 1.12
        mid = (hi + lo) / 2
        ax.set_xlim(mid[0] - span / 2, mid[0] + span / 2)
        ax.set_ylim(mid[1] - span / 2, mid[1] + span / 2)
        ax.set_aspect("equal")

        if len(centres) > 1:
            ax.scatter(
                [centres[0, 0]], [centres[0, 1]], s=26, facecolors="none",
                edgecolors=[INK_2], linewidths=1.0, zorder=5,
            )
            ax.annotate(
                "START", xy=(centres[0, 0], centres[0, 1]), xytext=(8, 6),
                textcoords="offset points", ha="left", va="bottom",
                family=MONO, fontsize=7, color=INK_2, zorder=6,
            )
        self._draw_camera_marker(ax, centres[-1], headings[-1], span * 0.055)

        self._map_frame(ax, span)

    def _draw_local(self, state, pose_history):
        ax = self.ax_local
        ax.cla()
        ax.set_facecolor(BG)
        self._panel_title(ax, "local view", f"last {LOCAL_POSES} poses")

        centres, headings = self._camera_centres(pose_history[-LOCAL_POSES:])
        if len(centres) == 0:
            return
        here = centres[-1]

        landmarks = state.X[[0, 2], :]
        radius = None
        if landmarks.shape[1] > 0:
            distances = np.linalg.norm(landmarks - here[:, None], axis=0)
            # Median distance, not mean: a handful of far landmarks must not
            # decide how far the local view zooms out.
            radius = self.range_threshold * np.median(distances)
            near = landmarks[:, distances <= radius]
            if near.shape[1] > 0:
                ax.scatter(
                    near[0], near[1], s=3.4, c=[BLUE], alpha=0.45, linewidths=0, zorder=2
                )

        path_reach = np.abs(centres - here).max() if len(centres) > 1 else 0.0
        if radius is None or not np.isfinite(radius) or radius <= 0:
            radius = max(path_reach, 1e-6)
        radius = max(radius, path_reach * 1.1, 1e-6)

        ax.plot(
            centres[:, 0], centres[:, 1], color=RED, linewidth=1.5, zorder=5,
            solid_capstyle="round",
        )
        self._draw_camera_marker(ax, here, headings[-1], radius * 0.10)

        ax.set_xlim(here[0] - radius, here[0] + radius)
        ax.set_ylim(here[1] - radius, here[1] + radius)
        ax.set_aspect("equal")
        self._map_frame(ax, 2 * radius)
        ax.annotate(
            "u = bootstrap baseline; monocular scale is relative",
            xy=(0, 0),
            xycoords="axes fraction",
            xytext=(0, -14),
            textcoords="offset points",
            ha="left",
            va="top",
            family=MONO,
            fontsize=7,
            color=INK_3,
        )

    # ------------------------------------------------------------------

    def update(
        self,
        state,
        image_curr: np.ndarray,
        pose_history: list,
        flow: tuple | None = None,
        inlier_ratio: float | None = None,
        fps: float | None = None,
    ):
        if not self._axes_built:
            self._build_axes(image_curr.shape)

        self._draw_header(state, inlier_ratio, fps)
        self._draw_frame(state, image_curr, flow)
        self._draw_counts(state)
        self._draw_trajectory(state, pose_history)
        self._draw_local(state, pose_history)

        if self.save_dir is not None:
            path = os.path.join(self.save_dir, f"frame_{self.n_saved:05d}.png")
            self.fig.savefig(path, facecolor=BG, dpi=DPI)
            self.n_saved += 1
        else:
            plt.draw()
            plt.pause(0.001)


def get_camera_yaw_in_xz(pose_3x4: np.ndarray) -> float:
    R = pose_3x4[:3, :3]
    z_world = R[2, :]
    return np.arctan2(z_world[2], z_world[0])
