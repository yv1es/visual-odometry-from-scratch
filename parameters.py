import numpy as np

# Bootstrapping
K_BOOTSTRAP = 15

# Localication
MIN_LOCALIZATION_K = 5
PNP_RANSAC_ITERATIONS = 3000

MIN_INLIERS = 0

MAX_TRACKED_KEYPOINTS = 5000
MAX_CANDIDATES = 5000
MIN_CANDIDATE_DISTANCE = 6.0  # px, keep fresh candidates off existing tracks

TRIANGULATION_ANGLE_THRESHOLD = np.deg2rad(1.5)

KLT_WINDOW = 5
KLT_PYR_LEVELS = 5
KLT_MAX_FB_ERROR = 1.0  # px, forward-backward tracking consistency

# Triangulation guards
MAX_REPROJECTION_ERROR = 2.0  # px, in both views that created the landmark
MAX_LANDMARK_DEPTH = 100.0  # in units of the bootstrap baseline

# Sliding-window bundle adjustment
USE_BUNDLE_ADJUSTMENT = True
BA_EVERY = 4  # run it every N frames
BA_WINDOW = 12  # consecutive frames in the window
BA_FIXED_KEYFRAMES = 2  # oldest ones held fixed: anchors the window and the scale
BA_MIN_OBSERVATIONS = 3  # views a landmark needs before it is worth refining
BA_MAX_LANDMARKS = 180  # best-observed landmarks kept in the solve
BA_MAX_ITERATIONS = 20
