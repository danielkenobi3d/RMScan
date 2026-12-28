"""Work out exactly where each photo was taken, at real scale (COLMAP)."""
import numpy as np
import pycolmap

GOOD_ERROR = 1.5  # pixels; refined poses worse than this are not trusted


def set_up_database(capture, database_path, max_features):
    for name, cam in capture.cameras.items():
        names = [p.image for p in capture.photos if p.camera == name]
        if not names:
            continue
        reader = pycolmap.ImageReaderOptions()
        params = [cam.fx, cam.fy, cam.cx, cam.cy]
        if cam.distortion:
            k1, k2, k3, p1, p2 = cam.distortion
            reader.camera_model = "FULL_OPENCV"
            params += [k1, k2, p1, p2, k3, 0, 0, 0]
        else:
            reader.camera_model = "PINHOLE"
        reader.camera_params = ",".join(repr(float(v)) for v in params)
        extraction = pycolmap.FeatureExtractionOptions()
        extraction.sift.max_num_features = max_features
        pycolmap.extract_features(database_path, capture.images, names, pycolmap.CameraMode.SINGLE,
                                  reader, extraction)


def choose_pairs(capture, max_angle):
    """Photos to compare: looking the same way within max_angle degrees."""
    views = np.array([p.world_from_camera[:3, 2] for p in capture.photos])
    angles = np.degrees(np.arccos(np.clip(views @ views.T, -1, 1)))
    first, second = np.nonzero(np.triu(angles < max_angle, 1))
    together = {tuple(sorted(pair)) for pair in capture.pairs()}
    return sorted(together | set(zip(first.tolist(), second.tolist())))


def from_headset_poses(capture, work, refine_lens):
    """Start from the headset's poses and let the photos correct them."""
    database_path = work / "database.db"
    poses = {p.image: p.world_from_camera for p in capture.photos}
    rec = pycolmap.Reconstruction()
    with pycolmap.Database.open(database_path) as database:
        for camera in database.read_all_cameras():
            rec.add_camera_with_trivial_rig(camera)
        for image in database.read_all_images():
            camera_from_world = np.linalg.inv(poses[image.name])[:3]
            rec.add_image_with_trivial_frame(
                pycolmap.Image(name=image.name, camera_id=image.camera_id, image_id=image.image_id),
                pycolmap.Rigid3d(camera_from_world))

    adjust = pycolmap.BundleAdjustmentOptions()
    adjust.print_summary = False
    adjust.refine_focal_length = adjust.refine_principal_point = refine_lens
    adjust.refine_extra_params = refine_lens
    adjust.ceres.loss_function_type = pycolmap.LossFunctionType.SOFT_L1
    # The first pass must tolerate the headset's tracking error, a few millimetres.
    for allowed in (24.0, 8.0, 4.0, 2.0):
        options = pycolmap.IncrementalPipelineOptions()
        options.mapper.filter_max_reproj_error = allowed
        options.triangulation.complete_max_reproj_error = allowed
        options.triangulation.merge_max_reproj_error = allowed
        step = work / "sparse_step"
        step.mkdir(exist_ok=True)
        rec = pycolmap.triangulate_points(rec, database_path, capture.images, step, options=options)
        if rec.num_points3D() < 50:
            return None
        pycolmap.bundle_adjustment(rec, adjust)
        rec.update_point_3d_errors()
    return rec


def from_photos_only(capture, work, refine_lens):
    """Ignore the headset's poses. Slower, and needs plenty of surface detail."""
    options = pycolmap.IncrementalPipelineOptions()
    options.multiple_models = False
    options.ba_refine_focal_length = options.ba_refine_extra_params = refine_lens
    options.mapper.abs_pose_refine_focal_length = False
    options.mapper.abs_pose_refine_extra_params = False
    out = work / "sparse_photos"
    out.mkdir(exist_ok=True)
    models = pycolmap.incremental_mapping(work / "database.db", capture.images, out, options)
    return max(models.values(), key=lambda m: m.num_reg_images()) if models else None


def quality(rec, capture):
    """Median pixel error, and the share of photos that ended up with a trusted place."""
    if rec is None or rec.num_points3D() == 0:
        return float("inf"), 0.0
    placed = sum(1 for i in rec.reg_image_ids() if rec.image(i).num_points3D >= 30)
    errors = [point.error for point in rec.points3D.values()]
    return float(np.median(errors)), placed / len(capture.photos)


def rigid_fit(source, target):
    """Rotation and translation that best move source points onto target points."""
    a, b = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((target - b).T @ (source - a))
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    return rotation, b - rotation @ a


def to_real_scale(rec, capture, scale_source):
    """Scale rec to metres and put it in the headset's world, which has y up.

    Photos can't show size on their own. It comes from the known distance between
    the two cameras. How far the headset says it moved gives a second opinion.
    """
    centres = {rec.image(i).name: rec.image(i).projection_center() for i in rec.reg_image_ids()}
    known, measured = [], []
    for a, b in capture.pairs():
        a, b = capture.photos[a], capture.photos[b]
        if a.image in centres and b.image in centres:
            known.append(np.linalg.norm(a.world_from_camera[:3, 3] - b.world_from_camera[:3, 3]))
            measured.append(np.linalg.norm(centres[a.image] - centres[b.image]))
    if not known:
        raise RuntimeError("No left and right photo pair could be placed, so the real size is unknown.")
    ratios = np.array(known) / np.array(measured)
    from_cameras = float(np.median(ratios))
    spread = float(1.4826 * np.median(np.abs(ratios / from_cameras - 1)) * 100)

    photos = [p for p in capture.photos if p.image in centres]
    source = np.array([centres[p.image] for p in photos])
    target = np.array([p.world_from_camera[:3, 3] for p in photos])
    rotation, _ = rigid_fit(source, target)
    moved = (source - source.mean(0)) @ rotation.T
    from_headset = float(((target - target.mean(0)) * moved).sum() / (moved ** 2).sum())

    scale = from_cameras if scale_source == "cameras" else from_headset
    rotation, translation = rigid_fit(source * scale, target)
    rec.transform(pycolmap.Sim3d(scale, pycolmap.Rotation3d(rotation), translation))
    return {
        "scale_source": scale_source,
        "stereo_pairs_used": len(known),
        "stereo_pair_spread_percent": round(spread, 3),
        "headset_vs_cameras_percent": round((from_headset / from_cameras - 1) * 100, 3),
    }


def solve(capture, work, source="auto", scale_source="cameras", refine_lens=False,
          max_features=8192, max_angle=60.0):
    set_up_database(capture, work / "database.db", max_features)
    pairs = choose_pairs(capture, max_angle)
    pairs_file = work / "pairs.txt"
    pairs_file.write_text("".join(
        f"{capture.photos[a].image} {capture.photos[b].image}\n" for a, b in pairs))
    print(f"Comparing {len(pairs)} photo pairs.")
    pairing = pycolmap.ImportedPairingOptions()
    pairing.match_list_path = pairs_file
    pycolmap.match_image_pairs(work / "database.db", pairing_options=pairing)

    rec, used = None, "headset"
    if source in ("auto", "headset"):
        rec = from_headset_poses(capture, work, refine_lens)
    error, placed = quality(rec, capture)
    if source == "photos" or (source == "auto" and (error > GOOD_ERROR or placed < 0.8)):
        if source == "auto":
            print("The headset poses don't fit the photos well; trying from the photos alone.")
        other = from_photos_only(capture, work, refine_lens)
        other_error, other_placed = quality(other, capture)
        if source == "photos" or (other_placed, -other_error) > (placed, -error):
            rec, used, error, placed = other, "photos", other_error, other_placed
    if rec is None or placed < 0.3:
        raise RuntimeError(
            "The photos could not be lined up. Usual causes: a plain or shiny object, blur, or the "
            "object being moved between photos. A newspaper under the object helps a lot.")

    report = {"pose_source": used, "photos_placed_percent": round(placed * 100, 1),
              "median_pixel_error": round(error, 3)}
    report.update(to_real_scale(rec, capture, scale_source))
    return rec, report
