"""Render a made-up Quest-like capture of an object whose true size is known.

Needs Blender's Python module, which is only used for this test:
    pip install bpy numpy opencv-python-headless
    python make_synthetic.py OUTPUT_FOLDER [--shots 24] [--only 0:6]

The object is Blender's monkey head, scaled to exactly 200 mm wide, on a table.
The poses written to frames.jsonl carry tracking noise; the true ones go to
ground_truth.json. Camera numbers are similar to a Quest 3, not measured ones.
"""
import argparse
import json
import math
from pathlib import Path

import bpy
import cv2
import numpy as np
from mathutils import Matrix, Vector

SIZE = 1280
FOCAL = 870.0
RENDER_FOCAL = 780.0  # a wider view, so lens distortion can be added afterwards
BASELINE = 0.063
DISTORTION = [0.04, -0.03, 0.0005, -0.0004, 0.004]  # k1 k2 p1 p2 k3
WIDTH = 0.200
CV_FROM_GL = np.diag([1.0, -1.0, -1.0, 1.0])
Y_UP_FROM_Z_UP = np.array([[1.0, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]])


def noise_material(name, scale, dark, light):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    bsdf = next(n for n in nodes if n.type == "BSDF_PRINCIPLED")
    bsdf.inputs["Roughness"].default_value = 0.9
    coord = nodes.new("ShaderNodeTexCoord")
    noise = nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 8.0
    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position = 0.38
    ramp.color_ramp.elements[0].color = (*dark, 1)
    ramp.color_ramp.elements[1].position = 0.62
    ramp.color_ramp.elements[1].color = (*light, 1)
    middle = ramp.color_ramp.elements.new(0.5)
    middle.color = (light[0], dark[1], light[2] * 0.5, 1)
    links.new(coord.outputs["Object"], noise.inputs["Vector"])
    links.new(noise.outputs["Fac"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bsdf.inputs["Base Color"])
    return mat


def build_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.world = bpy.data.worlds.new("world")
    scene.world.use_nodes = True
    scene.world.node_tree.nodes["Background"].inputs[0].default_value = (1, 1, 1, 1)
    scene.world.node_tree.nodes["Background"].inputs[1].default_value = 0.6

    bpy.ops.mesh.primitive_monkey_add(size=1)
    head = bpy.context.object
    sub = head.modifiers.new("smooth", "SUBSURF")
    sub.levels = sub.render_levels = 3
    bpy.ops.object.modifier_apply(modifier=sub.name)
    bpy.ops.object.shade_smooth()
    points = np.array([v.co for v in head.data.vertices])
    points *= WIDTH / np.ptp(points[:, 0])
    points[:, 2] -= points[:, 2].min()  # stands on the table, z = 0
    points[:, :2] -= (points[:, :2].max(0) + points[:, :2].min(0)) / 2
    head.data.vertices.foreach_set("co", points.astype(np.float32).ravel())
    head.data.update()
    head.data.materials.append(noise_material("head", 45, (0.05, 0.12, 0.3), (0.9, 0.7, 0.35)))

    bpy.ops.mesh.primitive_plane_add(size=1.2)
    bpy.context.object.data.materials.append(
        noise_material("table", 30, (0.12, 0.08, 0.05), (0.75, 0.75, 0.7)))
    light = bpy.data.objects.new("lamp", bpy.data.lights.new("lamp", "AREA"))
    light.data.energy, light.data.size = 12, 1.0
    light.location = (0.5, -0.6, 1.4)
    light.rotation_euler = (Vector((0, 0, 0)) - light.location).to_track_quat("-Z", "Y").to_euler()
    scene.collection.objects.link(light)

    camera = bpy.data.objects.new("camera", bpy.data.cameras.new("camera"))
    camera.data.sensor_width = 36
    camera.data.lens = RENDER_FOCAL * 36 / SIZE
    camera.data.clip_start = 0.01
    scene.collection.objects.link(camera)
    scene.camera = camera
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 32
    scene.cycles.use_denoising = False
    scene.cycles.max_bounces = 3
    scene.render.resolution_x = scene.render.resolution_y = SIZE
    scene.render.use_persistent_data = True
    scene.view_settings.view_transform = "Standard"
    scene.render.image_settings.file_format = "PNG"
    return scene, camera, points


def write_shape(path):
    head = next(o for o in bpy.data.objects if o.type == "MESH" and o.data.materials[0].name == "head")
    corners = [Y_UP_FROM_Z_UP[:3, :3] @ np.array(v.co) for v in head.data.vertices]
    lines = ["v %.7f %.7f %.7f" % tuple(c) for c in corners]
    lines += ["f " + " ".join(str(i + 1) for i in face.vertices) for face in head.data.polygons]
    path.write_text("\n".join(lines) + "\n")


def rigid(rotation_vector, translation):
    out = np.eye(4)
    out[:3, :3] = cv2.Rodrigues(np.asarray(rotation_vector, float))[0]
    out[:3, 3] = translation
    return out


def pose_json(matrix):
    x, y, z = matrix[:3, 3]
    q = Matrix(matrix.tolist()).to_quaternion()
    return {"position": [x, y, z], "orientation_xyzw": [q.x, q.y, q.z, q.w]}


def write_session(folder, rig_from_camera, poses):
    """Write session.json and frames.jsonl the way the capture app does."""
    k1, k2, p1, p2, k3 = DISTORTION
    session = {"format": "rmscan-capture", "format_version": 1, "cameras": {
        name: {"image_width": SIZE, "image_height": SIZE, "fx": FOCAL, "fy": FOCAL,
               "cx": SIZE / 2, "cy": SIZE / 2, "distortion": [k1, k2, k3, p1, p2],
               # The rig here uses camera axes; the headset has y up and z backward.
               "head_from_camera": pose_json(CV_FROM_GL @ offset)}
        for name, offset in rig_from_camera.items()}}
    (folder / "session.json").write_text(json.dumps(session, indent=1))
    lines = []
    for i, pose in enumerate(poses):
        head = Y_UP_FROM_Z_UP @ pose @ CV_FROM_GL
        line = {"frame": i + 1}
        for name, offset in rig_from_camera.items():
            line[name] = {"image": f"images/{name}/{i + 1:06d}.jpg",
                          "sensor_timestamp_ns": i * 10**9, "xr_time_ns": i * 10**9,
                          "world_from_head": pose_json(head),
                          "world_from_camera": pose_json(Y_UP_FROM_Z_UP @ pose @ offset)}
        lines.append(json.dumps(line))
    (folder / "frames.jsonl").write_text("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("--shots", type=int, default=24)
    parser.add_argument("--only", default=None, help="render only shots A:B, to split the work")
    args = parser.parse_args()
    for side in ("left", "right"):
        (args.output / "images" / side).mkdir(parents=True, exist_ok=True)
    scene, camera, points = build_scene()

    # The two cameras, relative to the headset. They toe out by one degree each.
    rig_from_camera = {
        "left": rigid([0, math.radians(-1), 0], [-BASELINE / 2, 0.01, 0.05]),
        "right": rigid([0, math.radians(1), 0], [BASELINE / 2, 0.01, 0.05]),
    }
    rng = np.random.default_rng(7)
    true_poses, noisy_poses = [], []
    for i in range(args.shots):
        ring = i % 2
        turn = 2 * math.pi * (i + 0.5 * rng.uniform(-1, 1)) / args.shots
        tilt = math.radians([28, 55][ring])
        away = rng.uniform(0.44, 0.5)
        eye = Vector((math.cos(turn) * math.cos(tilt) * away, math.sin(turn) * math.cos(tilt) * away,
                      0.07 + math.sin(tilt) * away))
        target = Vector((*rng.uniform(-0.01, 0.01, 2), 0.07))
        gl = Matrix.Translation(eye) @ (target - eye).to_track_quat("-Z", "Y").to_matrix().to_4x4()
        pose = np.array(gl) @ CV_FROM_GL
        true_poses.append(pose)
        noisy_poses.append(pose @ rigid(np.radians(rng.normal(0, 0.3, 3)), rng.normal(0, 0.003, 3)))

    matrix = np.array([[FOCAL, 0, (SIZE - 1) / 2], [0, FOCAL, (SIZE - 1) / 2], [0, 0, 1]])
    grid = np.stack(np.meshgrid(np.arange(SIZE), np.arange(SIZE)), -1).astype(np.float64)
    straight = cv2.undistortPoints(grid.reshape(-1, 1, 2), matrix, np.array(DISTORTION)).reshape(SIZE, SIZE, 2)
    lookup = (straight * RENDER_FOCAL + (SIZE - 1) / 2).astype(np.float32)

    first, last = (int(x) for x in args.only.split(":")) if args.only else (0, args.shots)
    for i in range(first, min(last, args.shots)):
        for name, offset in rig_from_camera.items():
            camera.matrix_world = Matrix((true_poses[i] @ offset @ CV_FROM_GL).tolist())
            raw = args.output / f"raw_{i:03d}_{name}.png"
            scene.render.filepath = str(raw.resolve())
            bpy.ops.render.render(write_still=True)
            photo = cv2.remap(cv2.imread(str(raw)), lookup[..., 0], lookup[..., 1], cv2.INTER_LINEAR)
            cv2.imwrite(str(args.output / "images" / name / f"{i + 1:06d}.jpg"), photo,
                        [cv2.IMWRITE_JPEG_QUALITY, 95])
            raw.unlink()

    if first == 0:
        write_session(args.output, rig_from_camera, noisy_poses)
        truth = {"size_mm": (np.ptp(points, 0) * 1000).tolist()}
        (args.output / "ground_truth.json").write_text(json.dumps(truth, indent=1))
        write_shape(args.output / "ground_truth.obj")


if __name__ == "__main__":
    main()
