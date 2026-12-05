"""Conservative multi-view object localization and marker-based navigation candidates.

No per-object clicks, fallback demo coordinates, network downloads or motor commands.
Sparse observed-floor routes are candidates; they cannot certify real traversability.
"""
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from uuid import uuid4

import numpy as np

from segment_tabletop import get_predictor, write_results

VOCABULARY = ("cup", "bottle", "toy figurine", "box", "book", "headphones",
              "power strip", "laptop", "robot car", "tabletop", "earbud case")
CHINESE = dict(zip(VOCABULARY, ("杯子", "瓶子", "玩偶", "盒子", "书", "耳机",
                                  "插线板", "笔记本电脑", "小车", "桌面", "耳机盒")))
COLOR_NAMES = {"red": "红色", "orange": "橙色", "yellow": "黄色", "green": "绿色",
               "blue": "蓝色", "purple": "紫色"}
GS_ROTATION = np.array([-1., -1., 1.])
DEFAULT_MARKER_REPROJECTION_PX = 20.


def detection_prompt():
    # "tabletop" can be decoded as only a WordPiece suffix ("##op") by
    # thresholded text grounding. Use the single-word class "table" instead;
    # keep canonical table labels internal and never guess suffix meanings.
    # Case recognition has its own short prompt to avoid losing its noun tokens.
    return ". ".join("table" if word == "tabletop" else word
                     for word in VOCABULARY if word != "earbud case") + "."


def canonical_label(label):
    label = str(label).strip().lower()
    if label in ("table", "table top", "tabletop"):
        return "tabletop"
    if "mug" in label:
        return "cup"
    if "case" in label and ("earphone" in label or "earbud" in label):
        return "earbud case"
    return next((word for word in VOCABULARY if word in label), label)


def merge_cup_detections(broad, focused):
    """Recover mugs with a short prompt, merging only overlapping vessel masks.

    The long scene prompt sometimes calls the same travel mug a bottle. A
    focused mug detection may correct that instance, never all bottles.
    """
    return _merge_focused_masks(broad, focused, "cup", ("cup", "bottle"))


def merge_earbud_detections(broad, focused):
    return _merge_focused_masks(broad, focused, "earbud case",
                                ("earbud case", "headphones", "box", "cup", "bottle", "toy figurine", "book"))


def _merge_focused_masks(broad, focused, label, aliases):
    recovered = []
    for detection in sorted(focused, key=lambda item: float(item[1]), reverse=True):
        if canonical_label(detection[0]) != label:
            continue
        candidate = (label, *detection[1:])
        mask = np.asarray(candidate[3], dtype=bool)
        if any(_mask_iou(mask, existing[3]) >= .65 for existing in recovered):
            continue
        recovered.append(candidate)
    kept = [d for d in broad if canonical_label(d[0]) not in aliases
            or not any(_mask_iou(d[3], recovered_item[3]) >= .65 for recovered_item in recovered)]
    return kept + recovered


def _mask_iou(left, right):
    left, right = np.asarray(left, dtype=bool), np.asarray(right, dtype=bool)
    union = np.count_nonzero(left | right)
    return np.count_nonzero(left & right) / union if union else 0.


def robust_points(point_ids, xyz):
    ids = [pid for pid in sorted(point_ids) if pid in xyz and np.all(np.isfinite(xyz[pid]))]
    points = np.asarray([xyz[pid] for pid in ids], dtype=float).reshape(-1, 3)
    if len(points) < 3:
        return [], points
    distances = np.linalg.norm(points - np.median(points, axis=0), axis=1)
    median = np.median(distances)
    mad = np.median(np.abs(distances - median))
    keep = distances <= median + max(3.5 * 1.4826 * mad, median * .5, 1e-9)
    return [pid for pid, valid in zip(ids, keep) if valid], points[keep]


def associate_instances(detections, xyz, min_shared=3, min_points=6):
    """Join only mutually unambiguous same-class masks sharing reconstructed tracks.

    A track assigned to overlapping object masks in one view is removed. Components
    can contain only one mask from each view, preventing same-class instance merges.
    """
    detections = [{**d, "label": canonical_label(d["label"]), "point_ids": set(d["point_ids"])}
                  for d in detections]
    ownership = defaultdict(list)
    for index, detection in enumerate(detections):
        for pid in detection["point_ids"]:
            ownership[pid].append(index)
    reliable = set()
    for pid, indices in ownership.items():
        counts = Counter(detections[i]["view"] for i in indices)
        if max(counts.values()) == 1:
            reliable.add(pid)
    tracks = [d["point_ids"] & reliable for d in detections]
    candidates = defaultdict(list)
    for a, left in enumerate(detections):
        for b in range(a + 1, len(detections)):
            right = detections[b]
            if left["view"] == right["view"] or left["label"] != right["label"]:
                continue
            count = len(tracks[a] & tracks[b])
            if count >= min_shared and count / max(1, min(len(tracks[a]), len(tracks[b]))) >= .25:
                candidates[(a, right["view"])].append((count, b))
                candidates[(b, left["view"])].append((count, a))
    best = {}
    for key, matches in candidates.items():
        matches.sort(reverse=True)
        # Ties and near ties are ambiguous rather than evidence for a merge.
        if len(matches) == 1 or matches[0][0] >= matches[1][0] * 1.5:
            best[key] = matches[0][1]
    parent = list(range(len(detections)))
    views = [{d["view"]} for d in detections]

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    for (a, view), b in best.items():
        if best.get((b, detections[a]["view"])) != a:
            continue
        x, y = root(a), root(b)
        if x != y and not views[x] & views[y]:
            parent[y] = x
            views[x] |= views[y]
    groups = defaultdict(list)
    for i in range(len(detections)):
        groups[root(i)].append(i)
    instances, used = [], set()
    for indices in groups.values():
        if len({detections[i]["view"] for i in indices}) < 2:
            continue
        votes = Counter(pid for i in indices for pid in tracks[i])
        ids, points = robust_points({pid for pid, count in votes.items() if count >= 2}, xyz)
        if len(ids) < min_points:
            continue
        instances.append({"label": detections[indices[0]]["label"], "point_ids": ids,
                          "points": points, "detection_indices": indices,
                          "views": sorted({detections[i]["view"] for i in indices}),
                          "score": float(np.median([detections[i]["score"] for i in indices]))})
        used.update(indices)
    # A wrong class in one view does not invalidate correct multi-view tracks.
    # Competing multi-view classes on the same physical points must still be
    # resolved, rather than producing duplicate destinations at one location.
    rejected = set()
    for a, left in enumerate(instances):
        for b in range(a + 1, len(instances)):
            right = instances[b]
            if left["label"] == right["label"]:
                continue
            overlap = len(set(left["point_ids"]) & set(right["point_ids"]))
            if overlap / min(len(left["point_ids"]), len(right["point_ids"])) < .5:
                continue
            strength_a, strength_b = len(left["views"]) * left["score"], len(right["views"]) * right["score"]
            if strength_a >= 1.5 * strength_b:
                rejected.add(b)
            elif strength_b >= 1.5 * strength_a:
                rejected.add(a)
            else:
                rejected.update((a, b))
    instances = [instance for i, instance in enumerate(instances) if i not in rejected]
    used = {i for instance in instances for i in instance["detection_indices"]}
    unlocalized = [{"label": d["label"], "name": CHINESE.get(d["label"], d["label"]),
                    "view": d["view"], "score": float(d["score"]),
                    "reason": "未获得至少两个视角一致且无歧义的三维特征点"}
                   for i, d in enumerate(detections) if i not in used]
    return instances, unlocalized


def pose_for(view):
    pose = view.cam_from_world
    return pose() if callable(pose) else pose


def mask_samples(mask, pixels):
    pixels = np.asarray(pixels)
    valid = np.all(np.isfinite(pixels), axis=1)
    safe = np.where(np.isfinite(pixels), pixels, -1).astype(int)
    valid &= (safe[:, 0] >= 0) & (safe[:, 1] >= 0)
    valid &= (safe[:, 0] < mask.shape[1]) & (safe[:, 1] < mask.shape[0])
    result = np.zeros(len(pixels), dtype=bool)
    result[valid] = mask[safe[valid, 1], safe[valid, 0]]
    return result


def mask_contains_car_marker(mask, corners):
    """A mask covering the code is part of the marked car, not a destination."""
    if corners is None:
        return False
    corners = np.asarray(corners, dtype=float)
    if corners.shape != (4, 2) or not np.isfinite(corners).all():
        return False
    hits = mask_samples(mask, np.vstack([corners, corners.mean(axis=0)]))
    return bool(hits[-1] and np.count_nonzero(hits[:4]) >= 3)


def marker_projections(model, observations, corners=None):
    """Locate the code in blurred views using checked multi-view geometry.

    This does not depend on a successful table-plane/metric calibration. Direct
    observations remain usable if triangulation is unavailable or rejected.
    """
    projected = {name: record["corners"] for name, record in observations.items()}
    if corners is None:
        try:
            corners, _ = triangulate_marker(model, observations)
        except (ValueError, ImportError, AttributeError, RuntimeError):
            return projected
    for view in model.images.values():
        matrix = pose_for(view).matrix()
        local = corners @ matrix[:, :3].T + matrix[:, 3]
        if np.all(local[:, 2] > 1e-8):
            camera = model.cameras[view.camera_id]
            pixels = np.asarray([camera.img_from_cam(p[:2] / p[2]) for p in local])
            if np.isfinite(pixels).all():
                projected.setdefault(view.name, pixels)
    return projected


def floor_projector(view, camera, mask):
    pose = pose_for(view)
    matrix = pose.matrix()
    def observed(points):
        local = np.asarray(points) @ matrix[:, :3].T + matrix[:, 3]
        valid = local[:, 2] > 1e-8
        pixels = np.full((len(local), 2), np.nan)
        for i in np.flatnonzero(valid):
            pixels[i] = camera.img_from_cam(local[i, :2] / local[i, 2])
        return valid & mask_samples(mask, pixels)
    return observed


def detect_marker(image, diagnostics=None):
    import cv2
    aruco = cv2.aruco
    pixels = np.asarray(image)
    gray = cv2.cvtColor(pixels, cv2.COLOR_RGB2GRAY) if pixels.ndim == 3 else pixels
    height, width = gray.shape
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    info = diagnostics if diagnostics is not None else {}
    info.update(state="not_found", attempts=[])
    # Preserve the fast original pass; recovery is part of every upload's
    # backend processing, with no per-photo coordinates or manual code repair.
    stages = [("original", None, 1.), ("clahe", "contrast", 1.)]
    if max(width, height) >= 1000:
        stages.append(("clahe_half", "contrast", .5))
    if max(width, height) <= 5000:
        stages.append(("clahe_upscale", "contrast", 1.5))
    enhanced = None
    for name, processing, scale in stages:
        if processing and enhanced is None:
            enhanced = cv2.createCLAHE(clipLimit=2., tileGridSize=(8, 8)).apply(gray)
        test = pixels if processing is None else enhanced
        params = aruco.DetectorParameters()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        if processing:
            params.adaptiveThreshWinSizeMax = 99
            params.adaptiveThreshWinSizeStep = 4
            params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
        if scale != 1.:
            test = cv2.resize(test, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC if scale > 1 else cv2.INTER_AREA)
        corners, ids, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(test)
        found = [] if ids is None else ids.ravel().tolist()
        info["attempts"].append({"method": name, "image_size": [test.shape[1], test.shape[0]], "detected_ids": found})
        matches = [] if ids is None else [corners[i].reshape(4, 2) for i, ident in enumerate(ids.ravel()) if ident == 0]
        if len(matches) > 1:
            info["state"] = "ambiguous"
            raise ValueError("同一照片出现重复的 ArUco 0，无法确定小车标记")
        if matches:
            # COLMAP and masks keep original encoded pixels. Undo resize exactly,
            # including rounding on odd image dimensions, before triangulation.
            quad = matches[0].astype(float) / np.array([test.shape[1] / width, test.shape[0] / height])
            info.update(state="detected", method=name, corners=quad.tolist())
            return quad
    info["reason"] = "自动增强与多尺寸检测后仍未识别到 ArUco 0"
    return None


def triangulate_marker(model, observations, diagnostics=None,
                       max_reprojection_error_px=DEFAULT_MARKER_REPROJECTION_PX):
    from plan_car_route import triangulate
    limit = float(max_reprojection_error_px)
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError("定位码回投误差门槛必须是正的有限像素值")
    model_views = {view.name: view for view in model.images.values()}
    names = sorted(name for name in observations if name in model_views)
    info = diagnostics if diagnostics is not None else {}
    info.update(state="failed", candidate_views=names, used_views=[], rejected_views=[],
                max_reprojection_error_px=limit)
    if len(names) < 2:
        raise ValueError("需要至少两张已注册照片清晰看到 ArUco 0 才能定位小车")

    def fit(selected, record_initial_error=False):
        corners, errors = [], []
        for corner in range(4):
            records = {name: {"image_size": observations[name]["image_size"],
                              "corner": np.asarray(observations[name]["corners"])[corner].tolist()}
                       for name in selected}
            point, reprojection = triangulate(model, records, "corner")
            corners.append(point); errors.append(reprojection)
        maximum = float(max(value for corner_errors in errors for value in corner_errors.values()))
        if record_initial_error:
            info["all_view_max_error_px"] = maximum
        if maximum > limit:
            raise ValueError(f"小车标记多视角重投影误差超过 {limit:g} 像素（当前最大 {maximum:.1f} 像素），"
                             "尚未生成路线；请核对定位码是否平整、拍摄时车辆与场景是否保持不动")
        points = np.asarray(corners)
        marker_display_pose(points)  # Also require a coherent planar square.
        return points, errors

    def accept(result, selected, method):
        info.update(state="ready", method=method, used_views=list(selected),
                    rejected_views=[name for name in names if name not in selected],
                    max_error_px=float(max(value for item in result[1] for value in item.values())))
        return result

    try:
        return accept(fit(names, record_initial_error=True), names, "all_views")
    except ValueError as exc:
        original_error = str(exc)
    # Two conflicting measurements have no redundant view to adjudicate them.
    if len(names) < 3:
        info["reason"] = original_error
        raise ValueError(original_error)

    def view_error(points, name):
        view = model_views[name]
        camera, pose = model.cameras[view.camera_id], pose_for(view)
        local = points @ pose.matrix()[:, :3].T + pose.matrix()[:, 3]
        if (local[:, 2] <= 0).any():
            return float("inf")
        projected = camera.img_from_cam(local[:, :2] / local[:, 2, None])
        error = np.linalg.norm(projected - np.asarray(observations[name]["corners"]), axis=1)
        return float(error.max()) if np.isfinite(error).all() else float("inf")

    centers = {}
    for name in names:
        matrix = pose_for(model_views[name]).matrix()
        centers[name] = -matrix[:, :3].T @ matrix[:, 3]
    pairs = [(a, b) for i, a in enumerate(names) for b in names[i + 1:]]
    pairs.sort(key=lambda pair: np.linalg.norm(centers[pair[0]] - centers[pair[1]]), reverse=True)
    candidates, tried = [], set()
    for pair in pairs[:96]:
        try:
            seed, _ = fit(pair)
            inliers = tuple(name for name in names if view_error(seed, name) <= limit)
            # A strict majority prevents choosing arbitrarily between two poses.
            if len(inliers) < 2 or len(inliers) * 2 <= len(names) or inliers in tried:
                continue
            tried.add(inliers)
            result = fit(inliers)
            if any(view_error(result[0], name) > limit for name in inliers):
                continue
            maximum = max(value for item in result[1] for value in item.values())
            candidates.append((len(inliers), -maximum, inliers, result))
        except ValueError:
            continue
    if not candidates:
        info["reason"] = original_error + "；自动筛选后仍无占多数的一致视角"
        raise ValueError(info["reason"])
    candidates.sort(key=lambda candidate: candidate[:2], reverse=True)
    best = candidates[0]
    side = np.linalg.norm(np.roll(best[3][0], -1, axis=0) - best[3][0], axis=1).mean()
    for candidate in candidates[1:]:
        if candidate[0] == best[0] and np.linalg.norm(candidate[3][0].mean(0) - best[3][0].mean(0)) > side * .15:
            info["reason"] = "定位码出现多组相互矛盾的位姿，无法自动确定小车位置"
            raise ValueError(info["reason"])
    return accept(best[3], best[2], "multiview_consensus")


def marker_display_pose(corners):
    """Display the car at code height without implying a known axle/floor pose."""
    from auto_navigation_geometry import MARKER_LENGTH_TOLERANCE
    corners = np.asarray(corners, dtype=float)
    if corners.shape != (4, 3) or not np.isfinite(corners).all():
        raise ValueError("小车定位码角点无效")
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    side = float(lengths.mean())
    if side < 1e-10 or np.max(np.abs(lengths / side - 1)) > MARKER_LENGTH_TOLERANCE:
        raise ValueError("小车定位码边长不一致，暂不显示不可靠的朝向")
    directions = edges / lengths[:, None]
    diagonals = np.linalg.norm(corners[[2, 3]] - corners[[0, 1]], axis=1)
    if (np.max(np.abs(np.sum(directions * np.roll(directions, -1, axis=0), axis=1))) > .15
            or np.max(np.abs(diagonals / (side * math.sqrt(2)) - 1)) > MARKER_LENGTH_TOLERANCE):
        raise ValueError("小车定位码角点未形成正方形")
    center = corners.mean(axis=0)
    forward = (corners[0] + corners[1] - corners[2] - corners[3]) / 2
    canonical_up = np.cross(corners[1] - corners[0], forward)
    # Use the same all-corner least-squares plane as metric calibration.
    # A normal estimated from one edge doubles small opposing corner errors
    # and can incorrectly reject a majority of otherwise consistent views.
    _,_,axes=np.linalg.svd(corners-center,full_matrices=False)
    up=axes[-1]
    if up@canonical_up<0:up=-up
    if np.max(np.abs((corners - center) @ up)) > side * .03:
        raise ValueError("小车定位码角点不共面")
    forward-=float(forward@up)*up
    forward=forward/np.linalg.norm(forward)*side
    return {"state": "ready", "source": "aruco_marker", "marker_id": 0,
            "marker_length_tolerance": MARKER_LENGTH_TOLERANCE,
            "geometry": {"start": center.tolist(), "front": (center + forward).tolist(), "up": up.tolist()},
            "note": "拍摄时的定位码位置和车头方向；不代表行驶平面已标定"}


def dominant_color(image, mask):
    import cv2
    pixels = np.asarray(image)[mask]
    if len(pixels) < 40:
        return None
    hsv = cv2.cvtColor(pixels.reshape(1, -1, 3), cv2.COLOR_RGB2HSV)[0]
    saturated = (hsv[:, 1] > 95) & (hsv[:, 2] > 55)
    if saturated.mean() < .45:
        return None
    hue = hsv[saturated, 0].astype(float) * 2
    names = np.select([((hue < 18) | (hue >= 345)), hue < 45, hue < 75, hue < 170,
                       hue < 270], ["red", "orange", "yellow", "green", "blue"], default="purple")
    color, count = Counter(names).most_common(1)[0]
    return color if count / len(names) >= .75 else None


def gs_navigation(geometry, points):
    points = np.asarray(points, dtype=float)
    # An object point set avoids a false convex surface across sparse gaps.
    sampled = points[np.linspace(0, len(points) - 1, min(len(points), 2000), dtype=int)]
    return {"geometry": {key: (np.asarray(value) * GS_ROTATION).tolist()
                         for key, value in geometry.items()},
            "cup_outline": (sampled * GS_ROTATION).tolist()}


def table_support_mask(observed_floor, foreground, mode="foreground"):
    """Infer convex, continuous tabletop support under recognized occlusions.

    This concerns the supporting plane only. The objects' reconstructed points
    remain obstacles. Inference is bounded by the convex envelope of visible
    table pixels and foreground masks. Unexplained holes and foreground beyond
    that envelope stay unknown; inferred pixels never calibrate the plane.
    """
    import cv2
    floor=np.asarray(observed_floor,bool)
    foreground=np.asarray(foreground,bool)
    if mode=="observed_only":return floor.copy()
    if mode not in ("foreground","flat_tabletop"):raise ValueError("invalid table support mode")
    contours,_=cv2.findContours(floor.astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if not contours:return floor.copy()
    envelope=np.zeros_like(floor,dtype=np.uint8)
    hull=cv2.convexHull(np.vstack(contours))
    cv2.fillConvexPoly(envelope,hull,1)
    return envelope.astype(bool) if mode=="flat_tabletop" else floor | (envelope.astype(bool) & foreground)


def confirmed_car_points(instances, detections, xyz, calibration, car_detections=None):
    """Identify self surfaces, preserving independently localized objects.

    Car identity uses a multi-view instance, a mask covering the marker, or a
    car label tightly matching the marker-verified physical chassis footprint.
    A bounded 1cm neighborhood closes sparse semantic cracks, never consuming
    an independently localized cup or another target.
    """
    from scipy.spatial import cKDTree
    vehicle = calibration.get("vehicle", {})
    if vehicle.get("shape") != "rectangle":return set()
    protected = set().union(*(set(i["point_ids"]) for i in instances if i["label"] != "robot car"))
    start,front,up = [np.asarray(calibration["geometry"][k],float) for k in ("start","front","up")]
    forward=(front-start)/np.linalg.norm(front-start);right=np.cross(forward,up)
    scale=calibration["cm_per_scene_unit"]
    def near_body(pid):
        if pid not in xyz or not np.isfinite(xyz[pid]).all():return False
        delta=xyz[pid]-start
        # This is an identity-association gate, not the collision footprint.
        # Allow a one-body-length neighborhood for imperfect reconstructed
        # self surfaces; independently localized objects remain protected.
        return (math.hypot(delta@right,delta@forward)*scale <= max(vehicle["width_cm"],vehicle["length_cm"])
                and -.5 <= delta@up*scale <= 20.)
    seeds=set()
    # Self identity must tolerate a chassis called car/cup/box in different
    # views. Generic instance association intentionally rejects overlapping
    # class masks; that ambiguity must not turn the known vehicle into an
    # external obstacle. Require nearby car masks in independent views and
    # preserve every independently localized noncar object.
    nearby_car_masks=[]
    for detection in (car_detections if car_detections is not None else detections):
        if detection.get("label")!="robot car":continue
        ids=set(detection["point_ids"])
        nearby={pid for pid in ids if near_body(pid)}
        if len(nearby)>=2 and len(nearby)>=.7*len(ids):nearby_car_masks.append((detection["view"],nearby))
    if len({view for view,_ in nearby_car_masks})>=2:
        seeds.update(pid for _,ids in nearby_car_masks for pid in ids)
    # Reflective chassis may have a usable car mask in only one image. Its
    # reconstructed tracks are still multi-view geometry. A car label confined
    # to the measured footprint (plus 5mm association uncertainty) can identify
    # self surfaces without widening the physical collision footprint.
    for _,ids in nearby_car_masks:
        for pid in ids:
            delta=xyz[pid]-start
            if (abs(delta@right)*scale < vehicle["width_cm"]/2+.5
                    and abs(delta@forward)*scale < vehicle["length_cm"]/2+.5):seeds.add(pid)
    for instance in instances:
        if instance["label"] != "robot car":continue
        votes=Counter(pid for i in instance["detection_indices"] for pid in detections[i]["point_ids"])
        seeds.update(pid for pid,count in votes.items() if count>=2)
    seeds.update(pid for d in (car_detections if car_detections is not None else detections)
                 if d.get("car_part") for pid in d["point_ids"])
    seeds={pid for pid in seeds if pid not in protected and near_body(pid)}
    if not seeds:return set()
    # A reflective track can extend beyond the nominal square in the sparse
    # model. Follow connected, explicitly car-labelled tracks from the verified
    # chassis seeds. Do not flood through unlabelled space or another object.
    labelled=set().union(*(ids for _,ids in nearby_car_masks))-protected
    labelled=sorted(pid for pid in labelled if near_body(pid))
    if labelled:
        tree=cKDTree(np.asarray([xyz[pid] for pid in labelled]))
        pending=list(seeds)
        while pending:
            pid=pending.pop()
            for index in tree.query_ball_point(xyz[pid],1./scale):
                neighbor=labelled[index]
                if neighbor not in seeds:
                    seeds.add(neighbor)
                    pending.append(neighbor)
    tree=cKDTree(np.asarray([xyz[pid] for pid in sorted(seeds)]))
    return seeds|{pid for pid in xyz if pid not in protected and near_body(pid)
                  and tree.query(xyz[pid])[0]*scale <= 1.}


def route_to_instance(calibration, grid, points, stand_off_cm=2.):
    from auto_navigation_geometry import plan_grid_route
    geometry = calibration["geometry"]
    start, front, up = [np.asarray(geometry[k], dtype=float) for k in ("start", "front", "up")]
    center = np.median(points, axis=0)
    floor_center = center - (center - start) @ up * up
    toward = floor_center - start
    if np.linalg.norm(toward) < 1e-8:
        return None
    toward /= np.linalg.norm(toward)
    side = np.cross(up, toward)
    scale = calibration["cm_per_scene_unit"]
    vehicle = calibration.get("vehicle", {})
    if vehicle.get("shape") == "rectangle":
        heading = front-start
        heading /= np.linalg.norm(heading)
        right = np.cross(heading,up)
        lateral = (points-start)@right*scale
        travel = float(np.min((points-start)@heading)*scale - vehicle["length_cm"]/2 - stand_off_cm)
        # Nearby targets need not be centered in front of the chassis. First
        # try an approach along its current heading, avoiding an unnecessary
        # in-place turn with a much larger corner sweep.
        if (travel > .05 and lateral.min() <= vehicle["width_cm"]/2
                and lateral.max() >= -vehicle["width_cm"]/2):
            route = plan_grid_route(grid,start,front,start+heading*travel/scale)
            if route:
                route["geometry"]["target"] = center.tolist()
                route["stand_off_cm"] = stand_off_cm
                return route
    clearance = (calibration["car_width_cm"] / 2 + stand_off_cm) / scale
    candidates = []
    # Bounded approaches around the object. Its near support point and the car's
    # footprint determine the stand-off rather than a fixed center distance.
    for angle in (0, 30, -30, 60, -60, 90, -90, 135, -135, 180):
        radians = math.radians(angle)
        direction = toward * math.cos(radians) + side * math.sin(radians)
        near = float(np.min((points - floor_center) @ direction))
        stop = floor_center + direction * (near - clearance)
        route = plan_grid_route(grid, start, front, stop)
        if route:
            route["geometry"]["target"] = center.tolist()
            route["stand_off_cm"] = stand_off_cm
            candidates.append(route)
    return min(candidates, key=lambda item: item["distance_cm"]) if candidates else None


def _write_scene(workspace, scene):
    temporary = workspace / (uuid4().hex + ".json")
    temporary.write_text(json.dumps(scene, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(workspace / "semantic_scene.json")
    return scene


def cached_view_detections(workspace, view_name, size):
    """Read saved model outputs without changing masks or their instance IDs."""
    from PIL import Image
    files=sorted((Path(workspace)/"semantics").glob("view_*/results.json"),
                 key=lambda p:p.stat().st_mtime,reverse=True)
    for file in files:
        metadata=json.loads(file.read_text(encoding="utf-8"))
        if metadata.get("image")!=view_name:continue
        if (metadata.get("width"),metadata.get("height"))!=tuple(size):
            raise ValueError("缓存掩码尺寸与原图不一致")
        predictions,paths=[],[]
        for item in metadata["instances"]:
            path=(file.parent/item["mask"]).resolve()
            if not path.is_relative_to(file.parent.resolve()):raise ValueError("缓存掩码路径无效")
            with Image.open(path) as image:mask=np.asarray(image)>0
            if mask.shape!=(size[1],size[0]):raise ValueError("缓存掩码尺寸与原图不一致")
            predictions.append((item["label"],item["detection_score"],item["bbox_xyxy"],mask))
            paths.append(path)
        return file.parent,predictions,paths
    raise ValueError(f"{view_name} 没有可复用的识别掩码")


def automatic_scene(workspace, model, result, device="auto", marker_size_cm=5., car_width_cm=12.2,
                    marker_max_reprojection_px=DEFAULT_MARKER_REPROJECTION_PX,
                    car_shape="circle", car_length_cm=None,table_support_mode="observed_only",reuse_masks=False,
                    cup_action="approach"):
    """Return a dashboard scene, saving masks, overlays and semantic_scene.json.

    Inference uses cached weights only. Partial failures preserve view-only objects
    and explicitly report unavailable calibration or reachability.
    """
    from PIL import Image
    workspace = Path(workspace)
    output = workspace / "semantics"
    output.mkdir(parents=True, exist_ok=True)
    scene = {"name": "照片自动识别场景", "point_cloud": "scene.ply", "geometry": None, "auto_generated": True,
             "web_ready": False, "cm_per_scene_unit": None, "navigation_grid": None,
             "calibration": {"state": "failed"}, "targets": [],
             "semantics": {"state": "failed", "message": "尚无可靠识别结果", "unlocalized": []}}
    for key in ("gs_camera", "view_up", "view_right", "gs_ready"):
        if key in result:
            scene[key] = result[key]
    warnings, detections, floor_records, marker_records = [], [], [], {}
    images, excluded_parts, marker_diagnostics = {}, [], {}
    xyz = {int(pid): np.asarray(point.xyz, dtype=float) for pid, point in model.points3D.items()}
    try:
        if reuse_masks:
            from types import SimpleNamespace
            predictor=SimpleNamespace(device="cached")
        else:predictor = get_predictor(device, local_files_only=True)
    except Exception as exc:
        predictor = None
        warnings.append(f"本地识别模型不可用（不会自动下载）：{type(exc).__name__}: {str(exc)[:400]}")
    marker_error = None
    for index, view in enumerate(sorted(model.images.values(), key=lambda v: v.name)):
        camera = model.cameras[view.camera_id]
        try:
            image_path = (workspace / "images" / view.name).resolve()
            if not image_path.is_relative_to((workspace / "images").resolve()):
                raise ValueError("照片路径越出任务目录")
            with Image.open(image_path) as source:
                # COLMAP reads the encoded image pixels. Do not independently
                # EXIF-rotate masks, which would silently break track alignment.
                image = source.convert("RGB")
            if image.size != (camera.width, camera.height):
                raise ValueError("照片尺寸与 COLMAP 相机不一致；不能对错位掩码定位")
            images[view.name] = image
            try:
                marker_diagnostics[view.name] = {}
                marker = detect_marker(image, diagnostics=marker_diagnostics[view.name])
                if marker is not None:
                    marker_records[view.name] = {"image_size": list(image.size), "corners": marker}
            except (ImportError, AttributeError, ValueError) as exc:
                marker_error = str(exc)
        except Exception as exc:
            warnings.append(f"{view.name}: {type(exc).__name__}: {str(exc)[:400]}")
    marker_geometry, marker_corners, marker_errors, marker_pose_error = {}, None, None, None
    try:
        if marker_error:
            raise ValueError(marker_error)
        marker_corners, marker_errors = triangulate_marker(
            model, marker_records, diagnostics=marker_geometry,
            max_reprojection_error_px=marker_max_reprojection_px)
        scene["car_display_pose"] = marker_display_pose(marker_corners)
    except (ValueError, ImportError, AttributeError, RuntimeError) as exc:
        marker_pose_error = str(exc)
        marker_geometry.update(state="failed", reason=marker_pose_error)
        scene["car_display_pose"] = {"state": "failed", "reason": marker_pose_error}
    projected_markers = (marker_projections(model, marker_records, corners=marker_corners)
                         if marker_corners is not None else {name: r["corners"] for name, r in marker_records.items()})
    for index, view in enumerate(sorted(model.images.values(), key=lambda v: v.name)):
        if view.name not in images:
            continue
        camera = model.cameras[view.camera_id]
        image = images[view.name]
        try:
            if predictor is None:
                continue
            if reuse_masks:
                image_output,predicted,cached_paths=cached_view_detections(workspace,view.name,image.size)
            else:
                broad = predictor.segment(image, detection_prompt())
                focused = predictor.segment(image, "cup. mug. travel mug.", .35, .25)
                predicted = merge_cup_detections(broad, focused)
                cases = predictor.segment(image, "earphone case.", .3, .25)
                predicted = merge_earbud_detections(predicted, cases)
            image_output = output / f"view_{index:04d}"
            if reuse_masks:
                image_output=cached_paths[0].parent if cached_paths else image_output
            elif image_output.exists():
                # Each invocation normally has a fresh job directory. Keep older
                # evidence rather than replacing masks on a deliberate rerun.
                image_output = output / f"view_{index:04d}_{uuid4().hex[:8]}"
            if not reuse_masks:write_results(image_output, image, view.name, detection_prompt(), predictor.device, predicted,
                          inference_passes=[
                              {"prompt": detection_prompt(), "box_threshold": .4, "text_threshold": .3},
                              {"prompt": "cup. mug. travel mug.", "box_threshold": .35, "text_threshold": .25},
                              {"prompt": "earphone case.", "box_threshold": .3, "text_threshold": .25},
                          ])
            object_union = np.zeros((image.height, image.width), dtype=bool)
            normalized = [(canonical_label(label), float(score), box, np.asarray(mask, dtype=bool),
                           cached_paths[instance_id-1] if reuse_masks else image_output / f"mask_{instance_id:03d}.png")
                          for instance_id, (label, score, box, mask) in enumerate(predicted, 1)
                          if canonical_label(label) in VOCABULARY]
            for label, score, box, mask, _ in normalized:
                if label != "tabletop":
                    object_union |= mask
            pixels, point_ids = [], []
            for point in view.points2D:
                if point.has_point3D() and int(point.point3D_id) in xyz:
                    pixels.append(point.xy)
                    point_ids.append(int(point.point3D_id))
            pixels = np.asarray(pixels, dtype=float).reshape(-1, 2)
            floor_mask = np.zeros_like(object_union)
            for label, score, box, mask, mask_path in normalized:
                if label == "tabletop":
                    floor_mask |= mask & ~object_union
                    continue
                selected = mask_samples(mask, pixels)
                car_part = mask_contains_car_marker(mask, projected_markers.get(view.name))
                if car_part:
                    excluded_parts.append({"view": view.name, "label": label, "score": score,
                                           "reason": "覆盖小车定位码，属于车体部件，不作为导航目标"})
                detections.append({"view": view.name, "label": label, "score": score,
                                   "point_ids": {pid for pid, keep in zip(point_ids, selected) if keep},
                                   "color": dominant_color(image, mask), "car_part": car_part,
                                   "mask_path": str(mask_path)})
            if floor_mask.any():
                selected = mask_samples(floor_mask, pixels)
                support=table_support_mask(floor_mask,object_union,mode=table_support_mode)
                floor_records.append({"view": view, "camera": camera, "mask": support,
                                      "inferred_pixels":int(np.count_nonzero(support & ~floor_mask)),
                                      "point_ids": {pid for pid, keep in zip(point_ids, selected) if keep}})
        except Exception as exc:
            warnings.append(f"{view.name}: {type(exc).__name__}: {str(exc)[:400]}")
    target_detections = [d for d in detections if not d["car_part"]]
    instances, unlocalized = associate_instances(target_detections, xyz)
    scene["semantics"]["unlocalized"] = unlocalized
    scene["semantics"]["excluded_car_parts"] = excluded_parts
    floor_votes = Counter(pid for record in floor_records for pid in record["point_ids"])
    # Foreground wins over any table mask, including disagreements across views.
    object_ids = set().union(*(d["point_ids"] for d in detections)) if detections else set()
    floor_ids = {pid for pid, count in floor_votes.items() if count >= 2} - object_ids
    # A support plane spans the table. Object-cluster radial trimming would
    # erase valid peripheral tracks whenever a small textured patch dominates.
    # Keep all finite, multi-view, nonobject support; calibrate_marker checks
    # spatial coverage and plane residuals before any navigation is enabled.
    floor_ids = {pid for pid in floor_ids if np.isfinite(xyz[pid]).all()}
    floor_points = np.asarray([xyz[pid] for pid in sorted(floor_ids)], dtype=float).reshape(-1, 3)
    scene["diagnostics"] = {"registered_points": len(xyz), "marker_views": len(marker_records),
                            "marker_detection": marker_diagnostics,
                            "marker_geometry": marker_geometry,
                            "table_mask_views": len(floor_records), "table_track_candidates": len(floor_votes),
                            "table_confirmed_points": len(floor_points)}
    scene["diagnostics"]["table_inferred_support_pixels"] = sum(r["inferred_pixels"] for r in floor_records)
    scene["diagnostics"]["table_support_mode"] = table_support_mode
    scene["diagnostics"]["recognition_source"] = "cached_masks" if reuse_masks else "model_inference"
    calibration, grid = None, None
    try:
        if marker_pose_error:
            raise ValueError(marker_pose_error)
        corners, errors = marker_corners, marker_errors
        from auto_navigation_geometry import calibrate_marker, build_navigation_grid,MIN_TABLE_SUPPORT_POINTS
        if len(floor_points) < MIN_TABLE_SUPPORT_POINTS:
            raise ValueError(f"桌面有效三维点不足：当前 {len(floor_points)} 个，需要至少 {MIN_TABLE_SUPPORT_POINTS} 个，再进行平面质量与稳定性检查。"
                             f"模型共有 {len(xyz)} 个点；{len(floor_records)} 张照片检出了桌面掩码。")
        calibration = calibrate_marker(corners, marker_size_cm, floor_points,
                                       np.asarray([view.projection_center() for view in model.images.values()]),
                                       car_width_cm=car_width_cm,car_shape=car_shape,car_length_cm=car_length_cm)
        scene["calibration"] = {"state": "ready", **calibration,
                                "reprojection_errors_px": errors, "marker_id": 0,
                                "marker_geometry": marker_geometry,
                                "dictionary": "DICT_4X4_50"}
        scene["cm_per_scene_unit"] = calibration["cm_per_scene_unit"]
        scene["diagnostics"]["table_support_quality"]=calibration["plane_support"]
        scene["geometry"] = {**calibration["geometry"], "target": calibration["geometry"]["start"],
                             "stop": calibration["geometry"]["start"]}
        # Keep every nonfloor point, including car detections. The geometry
        # planner removes only the known initial chassis disk, preventing a
        # merged car/object mask from erasing a nearby real obstacle.
        own_ids=confirmed_car_points(instances,target_detections,xyz,calibration,car_detections=detections)
        scene["diagnostics"]["self_surface_points"]=len(own_ids)
        obstacles = np.asarray([point for pid, point in xyz.items()
                                if pid not in floor_ids and pid not in own_ids]).reshape(-1, 3)
        grid = build_navigation_grid(calibration, floor_points, obstacles,
                                     [floor_projector(r["view"], r["camera"], r["mask"]) for r in floor_records])
        scene["navigation_grid"] = grid
        if grid.get("diagnostics"):
            scene["diagnostics"]["navigation_grid"]=grid["diagnostics"]
    except (ValueError, ImportError, AttributeError, RuntimeError) as exc:
        if calibration is None:
            scene["calibration"] = {"state": "failed", "message": str(exc), "reason": str(exc)}
        else:
            scene["calibration"]["navigation_message"] = str(exc)
        warnings.append(str(exc))
    counts = Counter()
    for instance in instances:
        label = instance["label"]
        if label == "robot car":
            continue
        colors = [target_detections[i].get("color") for i in instance["detection_indices"]]
        colors = [color for color in colors if color]
        color = colors[0] if len(colors) >= 2 and len(set(colors)) == 1 else None
        base = ((color + "_") if color else "") + label.replace(" ", "_")
        counts[base] += 1
        target_id = base if counts[base] == 1 else f"{base}_{counts[base]}"
        name = COLOR_NAMES.get(color, "") + CHINESE.get(label, label)
        if counts[base] > 1:
            name += f" {counts[base]}"
        points = instance["points"]
        center = np.median(points, axis=0).tolist()
        geometry = {"target": center}
        target = {"id": target_id, "name": name, "keywords": [name, label, target_id],
                  "views": instance["views"], "point_count": len(points), "detection_score": instance["score"],
                  "geometry": geometry, "reachability": "needs_calibration", "stand_off_cm": 5.,
                  "unavailable_reason": scene["calibration"].get("message", "尚无可靠的小车位姿与尺度")}
        target["stand_off_cm"] = 2.
        if calibration:
            geometry.update(calibration["geometry"])
            target["reachability"] = "unknown"
            target["unavailable_reason"] = "未获得足够的已观测桌面建立保守通路"
        if grid:
            route = route_to_instance(calibration, grid, points)
            if route and label=="cup" and cup_action=="contact":
                from contact_navigation import target_contact_cells,plan_contact_route
                protected=set().union(*(set(other["point_ids"]) for other in instances if other is not instance))
                ids=set().union(*(target_detections[i]["point_ids"] for i in instance["detection_indices"]))
                ids-=protected|own_ids|floor_ids
                cells=target_contact_cells(grid,np.asarray([xyz[pid] for pid in sorted(ids)]))
                approach=route["geometry"]["stop"]
                contact=plan_contact_route(grid,calibration["geometry"]["start"],calibration["geometry"]["front"],
                                           approach,center,cells)
                if contact:
                    target.update(task="contact",stand_off_cm=0.,contact_overlap_cm=1.,
                                  contact_plan=dict(approach_stop=approach,target_cells=cells,gap_cm=2.,overlap_cm=1.,
                                                    direction=contact["contact_direction"]))
                route=contact
            if route:
                target.update({key: route[key] for key in ("geometry", "turn_deg", "distance_cm", "waypoints", "legs")})
                target["reachability"] = "reachable"
                target.pop("unavailable_reason", None)
                if not any("turn_deg" in item for item in scene["targets"]):
                    scene["geometry"] = route["geometry"]
            else:
                target["reachability"] = "blocked"
                target["unavailable_reason"] = "物体周边没有满足车身、障碍及未知区域净空的已观测通路"
        outline, highlight = points, {"highlight_source": "sparse_features"}
        if label == "cup" and (workspace / "gaussians.ply").is_file():
            try:
                from gs_mask_outline import dense_mask_outline
                outline, highlight = dense_mask_outline(workspace / "gaussians.ply", points,
                    [target_detections[i] for i in instance["detection_indices"]], model)
            except (ValueError, OSError, RuntimeError) as exc:
                highlight["highlight_warning"] = str(exc)
        target["gs_navigation"] = {**gs_navigation(target["geometry"], outline), **highlight}
        target["status"] = target["reachability"]
        scene["targets"].append(target)
    state = "completed" if predictor is not None and not warnings and not unlocalized else "partial"
    if predictor is None:
        state = "failed"
    scene["semantics"].update(state=state, warnings=warnings, registered_views=len(model.images),
                               localized_targets=len(scene["targets"]),
                               message=f"定位 {len(scene['targets'])} 个物体；{len(unlocalized)} 个单视角或歧义检测未定位。",
                               safety_note="稀疏照片通路仅为候选，无法保证电线、玻璃及动态障碍的实际可通行性。")
    if scene["diagnostics"]["table_inferred_support_pixels"]:
        scene["semantics"]["support_assumption"]="平整连续且边界为凸形的桌面；可见桌面包围范围内的物体遮挡下方按桌面推断，物体仍按三维障碍检查"
    if warnings:
        scene["semantics"]["message"] += " " + warnings[0]
    scene["semantics"]["reason"] = scene["semantics"]["message"]
    return _write_scene(workspace, scene)
