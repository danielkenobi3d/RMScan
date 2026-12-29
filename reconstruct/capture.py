"""Read a capture folder written by the Quest app (format rmscan-capture, version 1).

This is the only file that knows the folder layout. The rest of the code uses the
Capture class: metres, pixels with the origin at the top-left corner of the image,
camera axes x right, y down, z forward, and a world with y up.
"""
import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np


class CaptureError(Exception):
    """The capture folder can't be used. The message is written for the user."""


@dataclass
class Camera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    distortion: tuple | None  # k1, k2, k3, p1, p2


@dataclass
class Photo:
    image: str  # path relative to the capture folder's "images" folder
    camera: str
    shot: int  # photos of the same shot were taken together
    world_from_camera: np.ndarray  # 4x4


@dataclass
class Capture:
    folder: Path
    cameras: dict
    photos: list

    @property
    def images(self):
        return self.folder / "images"

    def pairs(self):
        """Photo pairs taken together, as (first, second) indices into photos."""
        by_shot = {}
        for index, photo in enumerate(self.photos):
            by_shot.setdefault(photo.shot, []).append(index)
        return [tuple(group) for group in by_shot.values() if len(group) == 2]


def matrix_from_pose(pose):
    x, y, z, w = np.array(pose["orientation_xyzw"], float) / np.linalg.norm(pose["orientation_xyzw"])
    out = np.eye(4)
    out[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    out[:3, 3] = pose["position"]
    return out


def read_capture(folder):
    folder = Path(folder)
    session_file = folder / "session.json"
    if not session_file.is_file():
        raise CaptureError(f"{folder} has no session.json, so it is not a capture folder.")
    session = json.loads(session_file.read_text(encoding="utf-8"))
    if session.get("format") != "rmscan-capture" or session.get("format_version") != 1:
        raise CaptureError(f"{session_file} is not an rmscan-capture version 1 file.")

    cameras = {}
    for name, c in session["cameras"].items():
        cameras[name] = Camera(c["image_width"], c["image_height"], c["fx"], c["fy"], c["cx"], c["cy"],
                               tuple(c["distortion"]) if c.get("distortion") else None)

    photos = []
    lines = (folder / "frames.jsonl").read_text(encoding="utf-8").splitlines()
    for number, line in enumerate(lines, 1):
        if not line.strip():
            continue
        try:
            frame = json.loads(line)
        except json.JSONDecodeError:
            if number == len(lines):  # the app was closed while writing
                print(f"Skipping the incomplete last line of {folder / 'frames.jsonl'}.")
                continue
            raise CaptureError(f"Line {number} of {folder / 'frames.jsonl'} is damaged.")
        for name in cameras:
            side = frame.get(name)
            if not side:
                continue
            path = folder / side["image"]
            if not path.is_file():
                print(f"Skipping {side['image']}: the file is missing.")
                continue
            photos.append(Photo(path.relative_to(folder / "images").as_posix(), name, frame["frame"],
                                matrix_from_pose(side["world_from_camera"])))
    capture = Capture(folder, cameras, photos)
    if len(photos) < 10:
        raise CaptureError(f"Only {len(photos)} photos found; at least 10 are needed, and 40 or more work better.")
    if not capture.pairs():
        raise CaptureError("No shot has both a left and a right photo, so the real size can't be found.")
    return capture
