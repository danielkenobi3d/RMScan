"""Build the surface and its texture (OpenMVS), and cut the object out."""
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import trimesh


def find_tool(name):
    prefix = Path(sys.prefix)
    folders = [prefix / "bin", prefix / "Library" / "bin", prefix / "Library" / "bin" / "OpenMVS"]
    search = os.pathsep.join([str(f) for f in folders] + [os.environ.get("PATH", "")])
    found = shutil.which(name, path=search)
    if not found:
        raise RuntimeError(f"{name} was not found. Activate the rmscan environment first (see README.md).")
    return found


def run_tool(work, name, *arguments):
    log = work / f"{name}.txt"
    command = [find_tool(name), "-w", str(work), *map(str, arguments)]
    with open(log, "w", encoding="utf-8") as output:
        code = subprocess.run(command, cwd=work, stdout=output, stderr=subprocess.STDOUT).returncode
    if code != 0:
        raise RuntimeError(f"{name} failed (code {code}). Its messages are in {log}.")


def look_at_point(world_from_cameras):
    """The point that all cameras aim at: nearest to every line of sight."""
    a, b = np.zeros((3, 3)), np.zeros(3)
    for pose in world_from_cameras:
        across = np.eye(3) - np.outer(pose[:3, 2], pose[:3, 2])
        a += across
        b += across @ pose[:3, 3]
    return np.linalg.solve(a, b)


def find_table(mesh, centre, radius):
    """The surface the object stands on, as (up, height, roughness), or None.

    Points p on it have p @ up == height. It may tilt a little and, like a cloth,
    be uneven. World y is up.
    """
    middles = mesh.triangles_center
    near = np.linalg.norm((middles - centre)[:, [0, 2]], axis=1) < radius * 1.5
    level = near & (np.abs(mesh.face_normals[:, 1]) > np.cos(np.radians(25)))
    points, areas = middles[level], mesh.area_faces[level]
    if len(points) < 50:
        return None
    rng = np.random.default_rng(0)
    best, best_area = None, 0.05 * np.pi * radius ** 2
    for _ in range(500):
        a, b, c = points[rng.choice(len(points), 3, p=areas / areas.sum())]
        up = np.cross(b - a, c - a)
        if np.linalg.norm(up) < 1e-6:
            continue
        up = up / np.linalg.norm(up) * (1 if up[1] > 0 else -1)
        if up[1] < np.cos(np.radians(15)):
            continue
        area = areas[np.abs((points - a) @ up) < 0.003].sum()
        if area > best_area:
            # Nothing much lies under a table. This rules out the lid of a box.
            under = mesh.area_faces[near & ((middles - a) @ up < -0.015)].sum()
            if under < 0.1 * mesh.area_faces[near].sum():
                best, best_area = (up, a), area
    if best is None:
        return None
    up, point = best
    for _ in range(3):  # fit the plane to everything close to it
        close = np.abs((points - point) @ up) < 0.005
        point = np.average(points[close], axis=0, weights=areas[close])
        offsets = (points[close] - point) * np.sqrt(areas[close])[:, None]
        up = np.linalg.svd(offsets, full_matrices=False)[2][2]
        up = up * (1 if up[1] > 0 else -1)
    distance = np.abs((points[close] - point) @ up)
    return up, float(point @ up), float(np.quantile(distance, 0.9))


def cut_out_object(mesh, centre, radius, keep_table):
    """Keep what is within radius of centre and, unless keep_table, above the table."""
    keep = np.linalg.norm(mesh.vertices - centre, axis=1) < radius
    table = None if keep_table else find_table(mesh, centre, radius)
    if table is not None:
        up, height, roughness = table
        keep &= mesh.vertices @ up > height + max(0.002, 1.5 * roughness)
    mesh = mesh.copy()
    mesh.update_faces(keep[mesh.faces].all(axis=1))
    mesh.remove_unreferenced_vertices()
    parts = trimesh.graph.connected_components(mesh.face_adjacency, nodes=np.arange(len(mesh.faces)))
    if len(parts) == 0:
        raise RuntimeError("Nothing was left after cutting out the object. Try a larger --radius or --keep-table.")
    largest = max(parts, key=lambda faces: mesh.area_faces[faces].sum())
    mesh.update_faces(np.isin(np.arange(len(mesh.faces)), largest))
    mesh.remove_unreferenced_vertices()
    return mesh, table


def size_mm(mesh, table):
    """Length, width and height in mm: the smallest upright box around the object."""
    up, bottom = (np.array([0.0, 1.0, 0.0]), None) if table is None else table[:2]
    side = np.cross(up, [1.0, 0.0, 0.0])
    side /= np.linalg.norm(side)
    flat = mesh.vertices @ np.stack([side, np.cross(up, side)], axis=1)
    best = None
    for angle in np.radians(np.arange(0, 90, 0.5)):
        turned = flat @ np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
        spans = np.ptp(turned, axis=0)
        if best is None or spans.prod() < best.prod():
            best = spans
    heights = mesh.vertices @ up
    height = heights.max() - (heights.min() if bottom is None else bottom)
    return [round(float(v) * 1000, 1) for v in (best.max(), best.min(), height)]


def save_glb(obj, glb):
    """Save the textured model as one file, with the texture inside."""
    scene = trimesh.load(obj, force="scene", process=False)
    for part in scene.geometry.values():
        part.visual.material = trimesh.visual.material.PBRMaterial(
            baseColorTexture=part.visual.material.image, metallicFactor=0.0, roughnessFactor=1.0)
    scene.export(glb)


def build(rec_folder, world_from_cameras, work, output, radius, keep_table, detail, refine):
    run_tool(work, "InterfaceCOLMAP", "-i", rec_folder, "-o", "scene.mvs",
             "--image-folder", str(rec_folder / "images") + os.sep)
    print("Measuring depth in every photo. This is the slow part.")
    run_tool(work, "DensifyPointCloud", "-i", "scene.mvs", "-o", "dense.mvs", "--resolution-level", detail,
             "--min-resolution", 300, "--estimate-roi", 0, "--crop-to-roi", 0, "--tower-mode", 0, "--remove-dmaps", 1)
    print("Building the surface.")
    run_tool(work, "ReconstructMesh", "-i", "dense.mvs", "-p", "dense.ply", "-o", "surface.ply",
             "--crop-to-roi", 0)
    centre = look_at_point(world_from_cameras)
    whole = trimesh.load(work / "surface.ply", process=False)
    if refine:
        print("Sharpening the surface.")
        near = whole.copy()
        near.update_faces((np.linalg.norm(near.vertices - centre, axis=1) < radius * 1.3)[near.faces].all(axis=1))
        near.remove_unreferenced_vertices()
        near.export(work / "near.ply")
        run_tool(work, "RefineMesh", "-i", "scene.mvs", "-m", "near.ply", "-o", "refined.ply",
                 "--resolution-level", detail)
        whole = trimesh.load(work / "refined.ply", process=False)
    model, table = cut_out_object(whole, centre, radius, keep_table)
    model.export(work / "object.ply")
    print("Adding the texture.")
    # OpenMVS 2.4.0's seam levelling (tested: the conda-forge CPU build on Linux) turns
    # most of the texture black, so it is off. Photos with equal exposure don't need it.
    run_tool(work, "TextureMesh", "-i", "scene.mvs", "-m", "object.ply", "-o", "model.obj",
             "--export-type", "obj", "--decimate", 1, "--close-holes", 0, "--empty-color", 0x808080,
             "--global-seam-leveling", 0, "--local-seam-leveling", 0)
    output.mkdir(parents=True, exist_ok=True)
    for path in work.glob("model*"):
        if path.suffix in (".obj", ".mtl", ".png", ".jpg"):
            shutil.copy2(path, output / path.name)
    save_glb(work / "model.obj", output / "model.glb")
    return {"size_mm": size_mm(model, table), "triangles": len(model.faces),
            "table_removed": table is not None}
