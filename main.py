from itertools import islice
import matplotlib.pyplot as plt
import numpy as np
import parameters as params

from bootstrap import bootstrapping_klt
from bundle_adjustment import SlidingWindow
from continuous_vo import process
from dataloader import get_image_iterator, get_intrinsics, Dataset
from visualizer import Visualizer


DATASET = Dataset.KITTI


def main():
    images = get_image_iterator(DATASET)
    K = get_intrinsics(DATASET)

    # Create Visualizer
    visualizer = Visualizer(dataset_name=DATASET.name)

    # Skip frames in the beginning for debugging
    # skipped_images = np.array(list(islice(images, 700)))
    # input("")

    # Bootstrap
    bootstrap_images = np.array(list(islice(images, params.K_BOOTSTRAP)))
    pose, s = bootstrapping_klt(bootstrap_images, K, plot=False)
    pose_history = [pose[:3, :]]
    window = (
        SlidingWindow(params.BA_WINDOW)
        if params.USE_BUNDLE_ADJUSTMENT
        else None
    )

    # The keypoints in the bootstrapped state live in the *last* bootstrap frame,
    # so that is the frame the first KLT step has to start from. Pulling a fresh
    # frame here instead used to shift every keypoint by one frame of motion.
    image_prev = bootstrap_images[-1]

    # Continuous operation
    for image_curr in images:
        s = process(
            s,
            image_curr,
            image_prev,
            K,
            pose_history,
            visualizer=visualizer,
            window=window,
        )
        image_prev = image_curr

    # Final show
    plt.show(block=True)


if __name__ == "__main__":
    main()
