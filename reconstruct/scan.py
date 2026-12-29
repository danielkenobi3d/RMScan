"""Turn a capture folder from the headset into a textured 3D model at real size.

    python scan.py CAPTURE_FOLDER OUTPUT_FOLDER
"""
import argparse
import contextlib
import json
import os
import shutil
import sys
import time
from pathlib import Path

import pycolmap

import poses
import surface
from capture import CaptureError, read_capture


@contextlib.contextmanager
def messages_to(path):
    """Send COLMAP's own messages, which skip Python's sys.stderr, to a file."""
    sys.stderr.flush()
    saved = os.dup(2)
    with open(path, "ab") as log:
        os.dup2(log.fileno(), 2)
    try:
        yield
    finally:
        os.dup2(saved, 2)
        os.close(saved)


def main():
    parser = argparse.ArgumentParser(description="Turn a headset capture into a textured, real-size 3D model.")
    parser.add_argument("capture", type=Path, help="folder with session.json, frames.jsonl and images")
    parser.add_argument("output", type=Path, help="folder for the finished model")
    parser.add_argument("--radius", type=float, default=0.2, metavar="METRES",
                        help="keep what is this close to the point the cameras aim at (default 0.2)")
    parser.add_argument("--keep-table", action="store_true", help="don't cut away the surface under the object")
    parser.add_argument("--detail", choices=["high", "normal", "fast"], default="normal",
                        help="photo size used for depth: full, half or quarter (default normal)")
    parser.add_argument("--no-refine", action="store_true", help="skip the final sharpening of the surface")
    parser.add_argument("--poses", choices=["auto", "headset", "photos"], default="auto",
                        help="where to start from when placing the photos (default auto)")
    parser.add_argument("--scale-from", choices=["cameras", "headset"], default="cameras",
                        help="real size from the distance between the cameras, or from headset tracking")
    parser.add_argument("--scale-correction", type=float, default=1.0, metavar="FACTOR",
                        help="ruler length divided by model length, from the ruler check in README.md")
    parser.add_argument("--refine-lens", action="store_true",
                        help="let the photos adjust the lens numbers too; needs many varied photos")
    args = parser.parse_args()

    sys.stdout.reconfigure(line_buffering=True)  # other programs read the progress lines live
    started = time.time()
    try:
        capture = read_capture(args.capture.resolve())
        output = args.output.resolve()
        work = output / "work"
        if work.exists():
            if not (work / "rmscan-work.txt").exists():
                raise CaptureError(f"{work} already exists and was not made by this script. Choose another output folder.")
            shutil.rmtree(work)
        work.mkdir(parents=True)
        (work / "rmscan-work.txt").write_text("Temporary files of scan.py. Safe to delete.\n")

        print(f"{len(capture.photos)} photos, {len(capture.pairs())} left and right pairs.")
        with messages_to(work / "COLMAP.txt"):
            rec, report = poses.solve(capture, work, args.poses, args.scale_from, args.refine_lens)
        if args.scale_correction != 1.0:
            rec.transform(pycolmap.Sim3d(args.scale_correction, pycolmap.Rotation3d(), [0, 0, 0]))
        report["scale_correction"] = args.scale_correction
        print(f"Photos placed: {report['photos_placed_percent']}%, "
              f"typical error {report['median_pixel_error']} pixels.")

        sparse = work / "sparse"
        sparse.mkdir()
        rec.write(sparse)
        flat = work / "flat"  # photos with the lens distortion taken out
        with messages_to(work / "COLMAP.txt"):
            pycolmap.undistort_images(flat, sparse, capture.images)
        cameras = [rec.image(i).cam_from_world().inverse().matrix() for i in rec.reg_image_ids()]
        detail = {"high": 0, "normal": 1, "fast": 2}[args.detail]
        report.update(surface.build(flat, cameras, work, output, args.radius, args.keep_table,
                                    detail, not args.no_refine))
    except (CaptureError, RuntimeError) as problem:
        sys.exit(f"Stopped: {problem}")

    report["minutes"] = round((time.time() - started) / 60, 1)
    (output / "report.json").write_text(json.dumps(report, indent=1))
    length, width, height = report["size_mm"]
    print(f"\nDone in {report['minutes']} minutes: {output / 'model.glb'}")
    print(f"Size: {length} x {width} mm, {height} mm high. Check one length with a ruler (see README.md).")
    if abs(report["headset_vs_cameras_percent"]) > 2:
        print(f"Warning: the headset's movement suggests a size {report['headset_vs_cameras_percent']:+.1f}% "
              "different, so don't rely on the size without the ruler check.")


if __name__ == "__main__":
    main()
