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
