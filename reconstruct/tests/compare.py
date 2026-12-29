"""Compare a finished model with the true shape made by make_synthetic.py.

    python compare.py CAPTURE_FOLDER OUTPUT_FOLDER

The model is moved and turned onto the true shape but never resized, except to
report how far off its size is.
"""
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree


def fit(source, target, with_scale):
    a, b = source.mean(0), target.mean(0)
    u, s, vt = np.linalg.svd((target - b).T @ (source - a) / len(source))
    signs = np.array([1, 1, np.linalg.det(u @ vt)])
    rotation = u @ np.diag(signs) @ vt
    scale = (s * signs).sum() / ((source - a) ** 2).sum(1).mean() if with_scale else 1.0
    return scale, rotation, b - scale * rotation @ a


def align(points, truth, with_scale):
    """Repeatedly match nearest points, ignoring the worst tenth."""
    tree, total = cKDTree(truth), 1.0
    for _ in range(60):
        distance, index = tree.query(points)
        good = distance < np.quantile(distance, 0.9)
        scale, rotation, move = fit(points[good], truth[index[good]], with_scale)
        points, total = scale * points @ rotation.T + move, total * scale
    return points, total


def main():
    capture, output = Path(sys.argv[1]), Path(sys.argv[2])
    # Points about 0.3 mm apart, so the spacing hardly adds to the error.
    truth = np.array(trimesh.sample.sample_surface(
        trimesh.load(capture / "ground_truth.obj", force="mesh"), 600000, seed=2)[0])
    model = trimesh.load(output / "work" / "object.ply", process=False)
    points, _ = trimesh.sample.sample_surface(model, 20000, seed=1)
    placed, _ = align(np.array(points), truth, False)
    _, rotation, move = fit(np.array(points), placed, False)
    dense = trimesh.sample.sample_surface(model, 600000, seed=3)[0] @ rotation.T + move
    _, scale = align(np.array(points), truth, True)
    error = cKDTree(truth).query(placed)[0] * 1000
    missing = cKDTree(dense).query(truth[::30])[0] * 1000
    print(f"Size error: {(1 / scale - 1) * 100:+.2f}%")
    print(f"Distance from model to true surface: median {np.median(error):.2f} mm, "
          f"95% within {np.quantile(error, 0.95):.2f} mm")
    print(f"True surface covered to within 1 mm: {(missing < 1).mean() * 100:.0f}%")


if __name__ == "__main__":
    main()
