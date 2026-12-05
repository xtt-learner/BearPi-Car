"""Recover a display silhouette from GS centers agreed upon by image masks.

This is visualization geometry only. Navigation keeps the separately checked
COLMAP tracks, scale and occupancy grid; a dense highlight does not enable motion.
"""
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.spatial import ConvexHull


def read_gaussian_centers(path):
    fields, count = [], None
    with Path(path).open("rb") as source:
        if source.readline() != b"ply\n" or source.readline().strip() != b"format binary_little_endian 1.0":
            raise ValueError("GS 高亮需要 Brush 的小端二进制 PLY")
        for _ in range(256):
            line = source.readline().decode("ascii").strip()
            if line == "end_header":
                break
            if line.startswith("element "):
                parts = line.split()
                if parts[1] != "vertex":
                    raise ValueError("GS PLY 含不支持的元素")
                count = int(parts[2])
            elif line.startswith("property "):
                parts = line.split()
                if len(parts) != 3 or parts[1] != "float":
                    raise ValueError("GS PLY 含不支持的属性")
                fields.append((parts[2], "<f4"))
        else:
            raise ValueError("GS PLY 文件头无效")
        if count is None or not 1 <= count <= 2_000_000 or not {"x", "y", "z", "opacity"} <= {k for k, _ in fields}:
            raise ValueError("GS PLY 缺少有效位置或透明度")
        data = np.fromfile(source, np.dtype(fields), count=count)
    if len(data) != count:
        raise ValueError("GS PLY 数据不完整")
    xyz = np.column_stack([data[key] for key in ("x", "y", "z")])
    return xyz[np.isfinite(xyz).all(axis=1) & (data["opacity"] > -2.2)]


def mask_consistent_points(points, seeds, views):
    if len(views) < 3:
        raise ValueError("完整物体高亮需要至少 3 个已注册掩码视角")
    seeds = np.asarray(seeds, dtype=float)
    if seeds.ndim != 2 or seeds.shape[1] != 3 or len(seeds) < 3 or not np.isfinite(seeds).all():
        raise ValueError("目标三维定位点无效")
    center = np.median(seeds, axis=0)
    spans = []
    for camera, pose, mask in views:
        if mask.shape != (camera.height, camera.width) or not mask.any():
            raise ValueError("物体掩码与相机尺寸不一致或为空")
        matrix = pose.matrix()
        depth = np.median((seeds @ matrix[:, :3].T + matrix[:, 3])[:, 2])
        if depth <= 0:
            raise ValueError("目标位于相机后方")
        y, x = np.where(mask)
        rays = camera.cam_from_img(np.array([[x.min(), y.min()], [x.max(), y.max()]], dtype=float))
        spans.append(float(np.linalg.norm(rays[1] - rays[0]) * depth))
    radius = max(float(np.median(spans)) * 1.5,
                 float(np.quantile(np.linalg.norm(seeds - center, axis=1), .98)) * 3)
    points = np.asarray(points, dtype=float)
    keep = np.isfinite(points).all(axis=1) & (np.linalg.norm(points - center, axis=1) <= radius)
    active = points[keep]
    for camera, pose, mask in views:
        matrix = pose.matrix()
        local = active @ matrix[:, :3].T + matrix[:, 3]
        facing = local[:, 2] > 1e-8
        active, local = active[facing], local[facing]
        if not len(active):
            break
        pixels = camera.img_from_cam(local[:, :2] / local[:, 2, None])
        inside = (np.isfinite(pixels).all(axis=1) & (pixels[:, 0] >= 0) & (pixels[:, 0] < camera.width)
                  & (pixels[:, 1] >= 0) & (pixels[:, 1] < camera.height))
        indices = np.flatnonzero(inside)
        x, y = pixels[inside].astype(int).T
        active = active[indices[mask[y, x]]]
    return active


def dense_mask_outline(path, seeds, records, model):
    model_views = {view.name: view for view in model.images.values()}
    views, sources = [], []
    for record in records:
        view = model_views[record["view"]]
        if record["view"] in {item["view"] for item in sources}:
            raise ValueError("同一视角存在多个物体掩码，不能生成完整高亮")
        camera = model.cameras[view.camera_id]
        mask_path = Path(record["mask_path"])
        with Image.open(mask_path) as image:
            mask = np.asarray(image.convert("L")) > 0
        pose = view.cam_from_world
        views.append((camera, pose() if callable(pose) else pose, mask))
        sources.append({"view": view.name, "mask": mask_path.parent.name + "/" + mask_path.name})
    selected = mask_consistent_points(read_gaussian_centers(path), seeds, views)
    if len(selected) < 20 or np.linalg.matrix_rank(selected - np.median(selected, axis=0)) < 3:
        raise ValueError("掩码内缺少足够的三维 GS 表面点")
    hull = ConvexHull(selected)
    outline = np.round(selected[hull.vertices], 6)
    return outline, {"highlight_source": "multiview_masks_on_gs", "highlight_views": sources,
                     "highlight_point_count": len(selected), "highlight_outline_points": len(outline)}
