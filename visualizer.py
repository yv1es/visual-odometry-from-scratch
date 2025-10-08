"""Live dashboard for the VO pipeline.

Three panels on one canvas. The bird's-eye map carries the layout: the
trajectory and the landmark cloud it has built up are what the pipeline is
for. Beside it, a smaller camera frame with its tracked keypoints and recent
tracks, and a compact strip counting what is being tracked.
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

RED = "#a0442c"  # brick: the camera path and the frustum on the map
# Tracked keypoints are yellow: they are drawn over a grey camera frame,
# where brick sank into the mid tones. YELLOW_INK is the same hue taken
# down far enough to stay legible on the off-white page.
YELLOW = "#ffc400"
YELLOW_INK = "#a87b00"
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

# Panel geometry, in pixels on a 1440 x 810 canvas (16:9, the size the clip is
# published at, so nothing has to be cropped to fit a card)
FIG_W, FIG_H = 1440, 810
DPI = 100
MARGIN = 36
HEADER_H = 50
TITLE_H = 26  # clearance above each panel for its title
GUTTER = 44  # between the left column and the map
MAP_W = 716  # the map gets about half the canvas, at full height
COUNTS_H = 158  # the count strip stays a strip
LEFT_W = FIG_W - 2 * MARGIN - MAP_W - GUTTER

TRACK_LENGTH = 6  # how many past positions a keypoint track remembers
COUNT_WINDOW = 200  # frames shown in the rolling count panel


class Visualizer:
    def __init__(self, dataset_name="", save_dir=None):
        self.dataset_name = dataset_name
        self.save_dir = save_dir
        if save_dir is not None:
            os.makedirs(save_dir, exist_ok=True)

        self.frame_numbers = []
        self.keypoint_counts = []
        self.candidate_counts = []
        self.cloud = []  # landmarks seen so far, for the top-down map
        self.fps_history = []  # smoothed, because bundle adjustment makes it jump
        self.tracks = {}  # rounded keypoint position -> list of past positions
        self.n_saved = 0

        self.fig = plt.figure(figsize=(FIG_W / DPI, FIG_H / DPI), dpi=DPI)
        self.fig.patch.set_facecolor(BG)
        self._axes_built = False
        self._notes_drawn = False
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
        content_bottom = MARGIN + 34  # room for tick labels under the strip

        # The map runs the full height of the content area on the right.
        map_x = MARGIN + LEFT_W + GUTTER
        self.ax_traj = self.fig.add_axes(
            self._rect(map_x, content_bottom, MAP_W, content_top - content_bottom)
        )

        # Left column: the camera frame hangs from the top, the count strip
        # sits on the bottom, both flush with the map's edges.
        frame_w = min(LEFT_W, (content_top - content_bottom - COUNTS_H) * img_w / img_h)
        frame_h = frame_w * img_h / img_w
        frame_x = MARGIN + (LEFT_W - frame_w) / 2
        self.ax_img = self.fig.add_axes(
            self._rect(frame_x, content_top - frame_h, frame_w, frame_h)
        )
        self.ax_counts = self.fig.add_axes(
            self._rect(MARGIN, content_bottom, LEFT_W, COUNTS_H)
        )

        # A short note centred in the space between them, so the left column
        # reads as three deliberate blocks rather than two with a hole between.
        band_top = content_top - frame_h
        band_bottom = content_bottom + COUNTS_H + TITLE_H
        self._notes_y = ((band_top + band_bottom) / 2 + 3 * 19 / 2) / FIG_H
        self._notes_x = frame_x / FIG_W

        for ax in (self.ax_img, self.ax_counts, self.ax_traj):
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

    def _draw_notes(self):
        if self._notes_drawn:
            return
        lines = [
            ("yellow", "keypoints the current pose is solved from"),
            ("slate", "candidates still waiting for enough parallax"),
            ("map", "every landmark triangulated so far, from above"),
        ]
        for i, (lead, text) in enumerate(lines):
            y = self._notes_y - i * 19 / FIG_H
            self.fig.text(
                self._notes_x, y, lead.upper(), va="top", ha="left",
                family=MONO, fontsize=7.5, color=INK_3,
            )
            self.fig.text(
                self._notes_x + 52 / FIG_W, y, text, va="top", ha="left",
                family=MONO, fontsize=7.5, color=INK_2,
            )
        self._notes_drawn = True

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
                "MONOCULAR VISUAL ODOMETRY",
                va="top",
                ha="left",
                family=MONO,
                fontsize=12.5,
                fontweight="bold",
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
            # Bundle adjustment only runs every few frames, so the raw number
            # flickers between two very different values; show the average.
            self.fps_history.append(fps)
            self.fps_history = self.fps_history[-24:]
            stats.append(("fps", f"{np.mean(self.fps_history):.1f}"))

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
                LineCollection(segments, colors=[YELLOW], linewidths=1.1, alpha=0.65)
            )

        if state.C.shape[1] > 0:
            ax.scatter(
                state.C[0],
                state.C[1],
                s=7,
                c=[BLUE],
                alpha=0.6,
                linewidths=0,
                zorder=3,
            )
        if state.P.shape[1] > 0:
            ax.scatter(
                state.P[0],
                state.P[1],
                s=11,
                c=[YELLOW],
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
        self._panel_key(ax, [("tracked", YELLOW_INK), ("candidate", BLUE)])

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

        ax.set_axisbelow(True)

        for values, colour in ((cd, BLUE), (kp, YELLOW_INK)):
            ax.fill_between(x, values, color=colour, alpha=0.08, linewidth=0)
            ax.plot(x, values, color=colour, linewidth=1.4, solid_capstyle="round")

        # Direct end labels instead of a legend box. Nudge them apart (never
        # onto each other) when the two series end close together.
        gap = abs(kp[-1] - cd[-1]) / top
        offsets = {"tracked": 10, "candidates": 10}
        if gap < 0.09:
            lower = "tracked" if kp[-1] <= cd[-1] else "candidates"
            offsets[lower] = -10
        for values, colour, label in ((kp, YELLOW_INK, "tracked"), (cd, BLUE, "candidates")):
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

        # The strip is short, so it carries the fewest ticks that still place
        # the curves; the end labels carry the current values.
        self._style_axes(ax)
        ax.yaxis.set_major_locator(MaxNLocator(2, integer=True, steps=[1, 2, 5, 10]))
        ax.xaxis.set_major_locator(MaxNLocator(4, integer=True, steps=[1, 2, 5, 10]))
        ax.tick_params(labelsize=7.5)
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
            color=INK_2, linewidth=1.4, solid_capstyle="butt", zorder=10,
        )
        for xt in (x0, x0 + frac):
            ax.plot(
                [xt, xt], [y0 - 0.018, y0 + 0.018], transform=ax.transAxes,
                color=INK_2, linewidth=1.4, zorder=10,
            )
        label = f"{step:g}" if step >= 1 else f"{step:.2g}"
        ax.annotate(
            f"{label} u", xy=(x0 + frac / 2, y0 + 0.028), xycoords="axes fraction",
            ha="center", va="bottom", family=MONO, fontsize=8.5, color=INK_2, zorder=10,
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
        ax.plot(poly[:, 0], poly[:, 1], color=RED, linewidth=1.4, zorder=7)
        ax.scatter(
            [tip[0]], [tip[1]], s=52, c=[RED], edgecolors=[BG], linewidths=2.0, zorder=8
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
                cloud[0], cloud[1], s=2.2, c=[BLUE], alpha=0.26, linewidths=0, zorder=2
            )

        ax.plot(
            centres[:, 0],
            centres[:, 1],
            color=RED,
            linewidth=2.0,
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
                [centres[0, 0]], [centres[0, 1]], s=46, facecolors="none",
                edgecolors=[INK_2], linewidths=1.2, zorder=5,
            )
            ax.annotate(
                "START", xy=(centres[0, 0], centres[0, 1]), xytext=(10, 7),
                textcoords="offset points", ha="left", va="bottom",
                family=MONO, fontsize=8, color=INK_2, zorder=6,
            )
        self._draw_camera_marker(ax, centres[-1], headings[-1], span * 0.035)

        ax.annotate(
            "u = bootstrap baseline; monocular scale is relative",
            xy=(1, 0), xycoords="axes fraction", xytext=(0, -16),
            textcoords="offset points", ha="right", va="top",
            family=MONO, fontsize=7.5, color=INK_3,
        )

        self._map_frame(ax, span)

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
        self._draw_notes()
        self._draw_frame(state, image_curr, flow)
        self._draw_counts(state)
        self._draw_trajectory(state, pose_history)

        if self.save_dir is not None:
            path = os.path.join(self.save_dir, f"frame_{self.n_saved:05d}.png")
            self.fig.savefig(path, facecolor=BG, dpi=DPI)
            self.n_saved += 1
        else:
            plt.draw()
            plt.pause(0.001)
