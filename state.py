from dataclasses import dataclass
import numpy as np


@dataclass
class S:
    i: int  # Frame number

    P: np.ndarray  # Keypoints (2, K)
    X: np.ndarray  # Landmarks (3, K)

    ids: np.ndarray  # Stable landmark ids (K,), so a landmark can be followed
    next_id: int  # Next unused landmark id

    C: np.ndarray  # Candidate keypoints (2, M)
    F: np.ndarray  # Candidate first observations (2, M)
    Tau: np.ndarray  # Candidate first camera poses, flattened 3x4 (12, M)
