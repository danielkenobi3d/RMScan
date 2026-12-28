"""Turn a Middlebury multi-view photo set (templeRing, dinoRing) into a capture folder.

    python from_middlebury.py UNZIPPED_FOLDER OUTPUT_FOLDER

The photos come from https://vision.middlebury.edu/mview/data/ and were taken with a
single camera on a robot arm, so neighbouring photos play the left and right camera.
Tracking noise like a headset's is added to each pair, so the poses need correcting.
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def pose_json(matrix):
    return {"position": matrix[:3, 3].tolist(),
            "orientation_xyzw": Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    lines = next(args.source.glob("*_par.txt")).read_text().split("\n")[1:]
    rows = [line.split() for line in lines if line.strip()]
    rng = np.random.default_rng(7)
    axes = np.diag([1.0, -1.0, -1.0, 1.0])
    session, frames = None, []
    for shot in range(len(rows) // 2):
        poses = {}
        for side, row in zip(("left", "right"), rows[2 * shot:2 * shot + 2]):
            numbers = np.array(row[1:], float)
            lens = numbers[:9].reshape(3, 3)
            camera_from_world = np.eye(4)
            camera_from_world[:3, :3] = numbers[9:18].reshape(3, 3)
            camera_from_world[:3, 3] = numbers[18:]
            poses[side] = np.linalg.inv(camera_from_world)
            photo = cv2.imread(str(args.source / row[0]))
            path = args.output / "images" / side / f"{shot + 1:06d}.jpg"
            path.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(path), photo, [cv2.IMWRITE_JPEG_QUALITY, 95])
        noise = np.eye(4)
        noise[:3, :3] = Rotation.from_rotvec(np.radians(rng.normal(0, 0.3, 3))).as_matrix()
        noise[:3, 3] = rng.normal(0, 0.003, 3)
        fixed = np.linalg.inv(poses["left"])
        frame = {"frame": shot + 1}
        for side in poses:
            noisy = poses["left"] @ noise @ fixed @ poses[side]
            frame[side] = {"image": f"images/{side}/{shot + 1:06d}.jpg",
                           "world_from_head": pose_json(poses["left"] @ noise @ axes),
                           "world_from_camera": pose_json(noisy)}
        frames.append(json.dumps(frame))
        # The file's pixel centres are whole numbers; the capture format's are at one half.
        session = session or {"format": "rmscan-capture", "format_version": 1, "cameras": {
            side: {"image_width": photo.shape[1], "image_height": photo.shape[0],
                   "fx": lens[0, 0], "fy": lens[1, 1], "cx": lens[0, 2] + 0.5, "cy": lens[1, 2] + 0.5,
                   "distortion": None} for side in ("left", "right")}}
    (args.output / "session.json").write_text(json.dumps(session, indent=1))
    (args.output / "frames.jsonl").write_text("\n".join(frames) + "\n")


if __name__ == "__main__":
    main()
