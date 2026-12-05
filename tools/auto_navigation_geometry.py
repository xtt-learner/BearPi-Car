"""Metric marker calibration and fail-closed tabletop navigation (no motor I/O).

Coordinates remain in the reconstruction's world frame. ArUco corners are TL,
TR, BR, BL in canonical marker order, with its top pointing toward the car front.
The marker center must be vertically above the axle midpoint, parallel to the
support plane. Legacy jobs use a disk; rectangular jobs retain raw collision
layers and check the chassis and its turn sweep at each motion pose.
"""
import heapq
import math
from collections import Counter

import numpy as np
from scipy.ndimage import distance_transform_edt, maximum_filter

MARKER_LENGTH_TOLERANCE = .15
MIN_TABLE_SUPPORT_POINTS = 6


def _points(value, name, minimum=0):
    result = np.asarray(value, dtype=float)
    if result.size == 0 and minimum == 0:
        return np.empty((0, 3))
    if result.ndim != 2 or result.shape[1] != 3 or len(result) < minimum or not np.isfinite(result).all():
        raise ValueError(f"{name} must contain at least {minimum} finite 3D points")
    return result


def _positive(value, name):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def _unit(value):
    length = np.linalg.norm(value)
    if not math.isfinite(length) or length < 1e-10:
        raise ValueError("direction is degenerate")
    return value / length


def calibrate_marker(corners, side_cm, floor_points, camera_centers, car_width_cm=12.2,
                     car_shape="circle", car_length_cm=None):
    """Return JSON calibration, or raise ValueError explaining unsafe geometry."""
    corners = _points(corners, "marker corners", 4)
    if len(corners) != 4:
        raise ValueError("exactly four canonical marker corners are required")
    side_cm = _positive(side_cm, "marker side_cm")
    car_width_cm = _positive(car_width_cm, "car width")
    if car_shape not in ("circle", "rectangle"):
        raise ValueError("invalid car shape")
    car_length_cm = _positive(car_length_cm if car_length_cm is not None else car_width_cm, "car length")
    edges = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(edges, axis=1)
    side = float(lengths.mean())
    if side < 1e-10 or np.max(np.abs(lengths / side - 1)) > MARKER_LENGTH_TOLERANCE:
        raise ValueError("marker edges disagree on metric scale or are not square")
    scale = side_cm / side
    directions = edges / lengths[:, None]
    diagonals = np.linalg.norm(corners[[2, 3]] - corners[[0, 1]], axis=1)
    if (np.max(np.abs(np.sum(directions * np.roll(directions, -1, axis=0), axis=1))) > .15
            or np.max(np.abs(diagonals / (side * math.sqrt(2)) - 1)) > MARKER_LENGTH_TOLERANCE):
        raise ValueError("marker corners do not form a square in canonical order")
    center = corners.mean(axis=0)
    _, _, marker_axes = np.linalg.svd(corners - center, full_matrices=False)
    marker_normal = marker_axes[-1]
    if np.max(np.abs((corners - center) @ marker_normal)) * scale > .15:
        raise ValueError("marker corners are not coplanar")

    floor = _points(floor_points, "table support points", MIN_TABLE_SUPPORT_POINTS)
    centroid = floor.mean(axis=0)
    _, spread, axes = np.linalg.svd(floor - centroid, full_matrices=False)
    if spread[1] / math.sqrt(len(floor)) * scale < side_cm / 2:
        raise ValueError("table points lack two-dimensional support-plane coverage")
    up = axes[-1]
    residuals = np.abs((floor - centroid) @ up) * scale
    if np.sqrt(np.mean(residuals ** 2)) > .35 or np.percentile(residuals, 95) > .6:
        raise ValueError("table support points are not sufficiently planar")
    # Estimate the complete fit's uncertainty at the marker, accounting for
    # residual noise, support baselines and extrapolation. A 0.5mm noise floor
    # prevents perfectly fitted sparse points from claiming zero uncertainty.
    noise_sigma=max(.05,float(np.linalg.norm(residuals)/math.sqrt(len(floor)-3)))
    leverage=1./len(floor)+float(np.sum((((center-centroid)@axes[:2].T)/spread[:2])**2))
    height_uncertainty=3.*noise_sigma*math.sqrt(leverage)
    angle_uncertainty=math.degrees(math.atan(3.*noise_sigma/(spread[1]*scale)))
    if height_uncertainty>.5 or angle_uncertainty>5.:
        raise ValueError(f"桌面平面外推不可靠：小车处高度预测不确定度 {height_uncertainty:.2f} cm，角度不确定度 {angle_uncertainty:.1f}°")
    # Leave-one-out fits still reject rank-deficient support and report
    # sensitivity. Their height shifts are not errors of the complete fit:
    # deleting a long baseline changes the geometry of the fitting problem.
    check_ids=range(len(floor)) if len(floor)<=32 else np.unique(np.linspace(0,len(floor)-1,16,dtype=int))
    max_angle=max_shift=0.
    reference_height=float((center-centroid)@up)
    for index in check_ids:
        subset=np.delete(floor,index,axis=0);origin=subset.mean(0)
        _,local_spread,local_axes=np.linalg.svd(subset-origin,full_matrices=False)
        if local_spread[1] <= max(1e-8/scale,3.*local_spread[2]):
            raise ValueError("桌面支撑不稳定：依赖单个特征点，移除后无法确定可靠平面")
        normal=local_axes[-1]
        if normal@up<0:normal=-normal
        max_angle=max(max_angle,math.degrees(math.acos(float(np.clip(normal@up,-1,1)))))
        max_shift=max(max_shift,abs(float((center-origin)@normal)-reference_height)*scale)
    plane_support={"method":"svd_full_fit_uncertainty_v2",
                   "point_count":len(floor),"minimum_points":MIN_TABLE_SUPPORT_POINTS,
                   "spread_cm":(spread/math.sqrt(len(floor))*scale).tolist(),
                   "rms_error_cm":float(np.sqrt(np.mean(residuals**2))),
                   "noise_sigma_cm":noise_sigma,"height_uncertainty_3sigma_cm":height_uncertainty,
                   "angle_uncertainty_3sigma_deg":angle_uncertainty,
                   "leave_one_out_max_angle_deg":max_angle,"leave_one_out_max_height_change_cm":max_shift}
    cameras = _points(camera_centers, "registered camera centers", 2)
    if np.max(np.linalg.norm(cameras - cameras[0], axis=1)) * scale < .5:
        raise ValueError("at least two independent camera positions are required")
    camera_heights = (cameras - centroid) @ up
    if np.median(camera_heights) < 0:
        up = -up
        camera_heights = -camera_heights
    if np.mean(camera_heights * scale > .5) < .75:
        raise ValueError("support-plane orientation is ambiguous from camera positions")
    if abs(float(marker_normal @ up)) < math.cos(math.radians(10)):
        raise ValueError("marker is not parallel to the table support plane")
    height = float((center - centroid) @ up)
    if height * scale < -.5 or height * scale > 20:
        raise ValueError("marker height is inconsistent with a car on the table")
    start = center - height * up
    forward = (corners[0] + corners[1] - corners[2] - corners[3]) / 2
    forward = _unit(forward - (forward @ up) * up)
    right = _unit(np.cross(forward, up))
    return {
        "cm_per_scene_unit": scale, "car_width_cm": car_width_cm,
        "marker_length_tolerance": MARKER_LENGTH_TOLERANCE,
        "plane_support":plane_support,
        "vehicle": {"shape": car_shape, "width_cm": car_width_cm, "length_cm": car_length_cm,
                    "margin_cm": .5},
        "geometry": {"start": start.tolist(), "front": (start + forward * side_cm / scale).tolist(),
                     "up": up.tolist()},
        "marker": {"corners": corners.tolist(), "side_cm": side_cm, "center": center.tolist()},
        "plane": {"normal": up.tolist(), "offset": -float(up @ centroid)},
        "basis": {"u": right.tolist(), "v": forward.tolist()},
    }


def build_navigation_grid(calibration, floor_points, obstacle_points, floor_views, margin_cm=2., cell_cm=None):
    """Build a JSON occupancy grid. Unknown space and table edges are inflated.

    Each floor_views callable represents an independent registered image and
    returns a boolean mask for world points projected inside its table mask.
    Only cells supported by two views are free. The known initial chassis disk
    may fill its own visual occlusion, but never its surrounding clearance.
    """
    scale = _positive(calibration["cm_per_scene_unit"], "scene scale")
    width_cm = _positive(calibration["car_width_cm"], "car width")
    vehicle = calibration.get("vehicle", {})
    rectangular = vehicle.get("shape") == "rectangle"
    cell_cm = cell_cm if cell_cm is not None else (.5 if rectangular else 1.)
    cell_cm = _positive(cell_cm, "grid cell size")
    margin_cm = float(margin_cm)
    if not math.isfinite(margin_cm) or margin_cm < 0:
        raise ValueError("clearance margin must be finite and nonnegative")
    floor = _points(floor_points, "table support points", MIN_TABLE_SUPPORT_POINTS)
    obstacles = _points(obstacle_points, "obstacle points")
    views = list(floor_views)
    if len(views) < 2 or not all(callable(view) for view in views):
        raise ValueError("at least two independent table-mask views are required")
    start = np.asarray(calibration["geometry"]["start"], float)
    up = _unit(np.asarray(calibration["geometry"]["up"], float))
    u = _unit(np.asarray(calibration["basis"]["u"], float))
    v = _unit(np.cross(up, u))
    xy = np.column_stack([(floor - start) @ u, (floor - start) @ v]) * scale
    low = np.floor(xy.min(axis=0) / cell_cm) * cell_cm
    high = np.ceil(xy.max(axis=0) / cell_cm) * cell_cm
    if rectangular:
        # Sparse feature extrema are not table edges. Search farther, but mark
        # added cells free only when the registered table masks support them.
        padding = max(width_cm, vehicle["length_cm"]) + margin_cm
        low -= math.ceil(padding / cell_cm) * cell_cm
        high += math.ceil(padding / cell_cm) * cell_cm
    size = np.ceil((high - low) / cell_cm).astype(int)
    width, height = map(int, size)
    if min(width, height) < 1 or max(width, height) > 1000 or width * height > 120000:
        raise ValueError("table grid is empty or exceeds 120000 cells; check scene scale or increase cell_cm")
    origin = start + (low[0] * u + low[1] * v) / scale
    rows, cols = np.indices((height, width))
    world = (origin + ((cols.ravel() + .5) * cell_cm / scale)[:, None] * u
             + ((rows.ravel() + .5) * cell_cm / scale)[:, None] * v)
    votes = np.zeros(len(world), dtype=np.uint32)
    # Batches bound inference/projection memory even for many source images.
    for view in views:
        for begin in range(0, len(world), 8192):
            points = world[begin:begin + 8192]
            try:
                visible = np.asarray(view(points))
            except Exception as exc:
                raise ValueError(f"table-mask visibility failed: {exc}") from exc
            if visible.shape != (len(points),) or visible.dtype.kind != "b":
                raise ValueError("table-mask visibility must return one boolean per world point")
            votes[begin:begin + len(points)] += visible
    observed = (votes >= 2).reshape(height, width)
    radius_cm = width_cm / 2
    initial_distance = np.linalg.norm(world - start, axis=1) * scale
    # Visibility and occupancy are sampled at cell centers. Fill centers inside
    # the known disk; the conservative cell allowance below handles discretizing
    # its boundary. Shrinking this disk would leave an artificial unknown ring
    # between the car's occlusion and the photographed table.
    observed |= (initial_distance <= radius_cm).reshape(height, width)
    forward = _unit(np.asarray(calibration["geometry"]["front"], float)-start)
    right = _unit(np.cross(forward, up))
    if rectangular:
        delta = world-start
        allowance = cell_cm * math.sqrt(2) / 2
        own = ((abs(delta@forward)*scale <= vehicle["length_cm"]/2+allowance)
               & (abs(delta@right)*scale <= width_cm/2+allowance))
        observed |= own.reshape(height,width)
    occupied = np.zeros((height, width), bool)
    cells = np.empty((0,2),dtype=int)
    if len(obstacles):
        delta = obstacles - start
        obstacle_height = delta @ up * scale
        planar = delta - (delta @ up)[:, None] * up
        outside_body = np.linalg.norm(planar, axis=1) * scale > radius_cm
        if rectangular:
            outside_body = ((abs(planar@forward)*scale > vehicle["length_cm"]/2)
                            | (abs(planar@right)*scale > width_cm/2))
        selected = obstacles[(obstacle_height >= .5) & (obstacle_height <= 20) & outside_body]
        positions = np.column_stack([(selected - origin) @ u, (selected - origin) @ v]) * scale / cell_cm
        cells = np.floor(positions).astype(int)
        # Points just beyond the grid can still overlap its clearance. Add a halo
        # so these obstacles are never silently discarded at the table boundary.
        halo = int(math.ceil((radius_cm + margin_cm) / cell_cm)) + 2
        obstacle_halo = np.zeros((height + 2 * halo, width + 2 * halo), bool)
        for col, row in cells:
            if -halo <= col < width + halo and -halo <= row < height + halo:
                obstacle_halo[row + halo, col + halo] = True
        if obstacle_halo.any():
            distance = distance_transform_edt(~obstacle_halo)[halo:halo + height, halo:halo + width] * cell_cm
            occupied = distance <= radius_cm + margin_cm + cell_cm * math.sqrt(2)
    # Padding makes everything beyond the finite table grid unknown/blocked.
    free_distance = distance_transform_edt(np.pad(observed, 1, constant_values=False))[1:-1, 1:-1] * cell_cm
    blocked = occupied | (free_distance <= radius_cm + margin_cm + cell_cm * math.sqrt(2))
    grid = {"version": 1, "origin": origin.tolist(), "basis_u": u.tolist(), "basis_v": v.tolist(),
            "up": up.tolist(), "cm_per_scene_unit": scale, "cell_cm": cell_cm,
            "width": width, "height": height, "blocked": blocked.tolist(),
            "start": start.tolist(), "front": calibration["geometry"]["front"],
            "inflation_cm": radius_cm + margin_cm}
    if rectangular:
        raw_obstacles = np.zeros((height,width),bool)
        for col,row in cells:
            if 0<=col<width and 0<=row<height:raw_obstacles[row,col]=True
        def odd_size(length):return int(math.ceil(length/cell_cm/2))*2+1
        unknown_blocked=maximum_filter(~observed,size=(odd_size(vehicle["length_cm"]),odd_size(width_cm)),
                                       mode="constant",cval=1)
        obstacle_blocked=maximum_filter(raw_obstacles,size=(odd_size(vehicle["length_cm"]+2*vehicle["margin_cm"]),
                                                            odd_size(width_cm+2*vehicle["margin_cm"])),
                                        mode="constant",cval=1)
        grid.update(vehicle=vehicle, observed=observed.tolist(), occupied=raw_obstacles.tolist(),
                    blocked=(unknown_blocked|obstacle_blocked).tolist(),
                    obstacle_cell_counts=[[row,col,count] for (row,col),count in
                        Counter((int(row),int(col)) for col,row in cells if 0<=col<width and 0<=row<height).items()])
        from vehicle_footprint import _Collision
        check=_Collision(grid)
        delta=start-origin
        p=np.array([delta@u,delta@v])*scale
        heading=math.atan2(forward@v,forward@u)
        unknown=check._intersects(~check.observed,p,heading,.15)
        obstacle=check._intersects(check.occupied,p,heading,check.margin+.15)
        grid["diagnostics"]={"planner":"rectangle_swept_motion","start_blocked_by_unknown":unknown,
                             "start_blocked_by_obstacle":obstacle,"width_cm":width_cm,
                             "length_cm":vehicle["length_cm"]}
    return grid


def _segment_clear(a, b, blocked):
    """Exact grid traversal, including both adjacent cells at corner crossings."""
    height, width = blocked.shape
    def free(col, row):
        return 0 <= col < width and 0 <= row < height and not blocked[row, col]
    col, row = np.floor(a).astype(int)
    end_col, end_row = np.floor(b).astype(int)
    if not free(col, row) or not free(end_col, end_row):
        return False
    delta = b - a
    step_x, step_y = np.sign(delta).astype(int)
    t_delta_x = abs(1 / delta[0]) if step_x else math.inf
    t_delta_y = abs(1 / delta[1]) if step_y else math.inf
    t_x = ((col + (step_x > 0) - a[0]) / delta[0]) if step_x else math.inf
    t_y = ((row + (step_y > 0) - a[1]) / delta[1]) if step_y else math.inf
    while (col, row) != (end_col, end_row):
        if abs(t_x - t_y) < 1e-12:
            if not free(col + step_x, row) or not free(col, row + step_y):
                return False
            col += step_x
            row += step_y
            t_x += t_delta_x
            t_y += t_delta_y
        elif t_x < t_y:
            col += step_x
            t_x += t_delta_x
        else:
            row += step_y
            t_y += t_delta_y
        if not free(col, row):
            return False
    return True


def plan_grid_route(grid, start, front, stop):
    """A* with exact endpoints, no corner cutting, and checked LOS simplification.

    Returns None for invalid poses, blocked endpoints or disconnected space.
    The supplied current pose is never snapped to a nearby free cell.
    """
    if grid.get("vehicle", {}).get("shape") == "rectangle":
        from vehicle_footprint import plan_rectangle_route
        return plan_rectangle_route(grid, start, front, stop)
    try:
        blocked = np.asarray(grid["blocked"], dtype=bool)
        if blocked.shape != (grid["height"], grid["width"]):
            return None
        scale = _positive(grid["cm_per_scene_unit"], "scene scale")
        cell_cm = _positive(grid["cell_cm"], "cell size")
        origin, u, v, up = (np.asarray(grid[key], float) for key in ("origin", "basis_u", "basis_v", "up"))
        poses = _points([start, front, stop], "route pose", 3)
        start, front, stop = poses
        if max(abs((poses[[0, 2]] - origin) @ up)) * scale > .5:
            return None
        heading = front - start
        heading -= (heading @ up) * up
        heading = _unit(heading)
        project = lambda point: np.array([(point - origin) @ u, (point - origin) @ v]) * scale / cell_cm
        a, b = project(start), project(stop)
        source, goal = tuple(np.floor(a).astype(int)), tuple(np.floor(b).astype(int))
        width, height = grid["width"], grid["height"]
        def free(col, row):
            return 0 <= col < width and 0 <= row < height and not blocked[row, col]
        if not free(*source) or not free(*goal):
            return None
        queue = [(math.dist(source, goal), 0., source)]
        costs, previous = {source: 0.}, {}
        while queue:
            _, cost, node = heapq.heappop(queue)
            if cost > costs[node]:
                continue
            if node == goal:
                break
            col, row = node
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = col + dx, row + dy
                if not free(*nxt) or (dx and dy and (not free(col + dx, row) or not free(col, row + dy))):
                    continue
                candidate = cost + math.hypot(dx, dy)
                if candidate < costs.get(nxt, math.inf):
                    costs[nxt], previous[nxt] = candidate, node
                    heapq.heappush(queue, (candidate + math.dist(nxt, goal), candidate, nxt))
        if goal not in costs:
            return None
        path = [goal]
        while path[-1] != source:
            path.append(previous[path[-1]])
        path.reverse()
        points = [a] + [np.asarray(cell, float) + .5 for cell in path] + [b]
        simplified = [points[0]]
        index = 0
        while index < len(points) - 1:
            farthest = len(points) - 1
            while farthest > index and not _segment_clear(points[index], points[farthest], blocked):
                farthest -= 1
            if farthest == index:
                return None
            if np.linalg.norm(points[farthest] - simplified[-1]) > 1e-9:
                simplified.append(points[farthest])
            index = farthest
        world = [origin + (point[0] * u + point[1] * v) * cell_cm / scale for point in simplified]
        world[0] = start
        world[-1] = stop
        legs = []
        for first, second in zip(world, world[1:]):
            direction = second - first
            distance = float(np.linalg.norm(direction) * scale)
            if distance < 1e-7:
                continue
            direction = _unit(direction)
            turn = math.degrees(math.atan2(float(np.cross(heading, direction) @ up), float(heading @ direction)))
            legs.append({"turn_deg": turn, "distance_cm": distance})
            heading = direction
        if not legs:
            return None
        return {"turn_deg": legs[0]["turn_deg"], "distance_cm": sum(leg["distance_cm"] for leg in legs),
                "geometry": {"start": start.tolist(), "front": front.tolist(), "up": up.tolist(),
                             "target": stop.tolist(), "stop": stop.tolist()},
                "waypoints": [point.tolist() for point in world], "legs": legs}
    except (ValueError, KeyError, TypeError, IndexError):
        return None
