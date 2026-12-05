"""Plan consecutive straight segments from the estimated car pose."""

import math
import copy
from threading import Lock

from run_car_route import route_actions, timed_actions


def subtract(a, b):
    return [x - y for x, y in zip(a, b)]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return [y * k - z * j, z * i - x * k, x * j - y * i]


def front_at(start, stop, old_front):
    heading_length = math.hypot(*subtract(old_front, start))
    displacement = subtract(stop, start)
    length = math.hypot(*displacement)
    return [x + heading_length * d / length for x, d in zip(stop, displacement)] if length else old_front


class SceneNavigation:
    """Used under the gateway's motion lock, including route generation."""

    def __init__(self, scene, level, forward_rate, left_rate, right_rate):
        self.scene = scene
        self.targets = {item["id"]: item for item in scene["targets"] if item["web_ready"]}
        self.scale = scene["cm_per_scene_unit"]
        self.level = level
        self.forward_rate = forward_rate
        self.left_rate = left_rate
        self.right_rate = right_rate
        self.revision = 0
        self.source = "start"
        self.pose = None

    def edit_pose(self, source, pose=None):
        self.source = source
        self.pose = pose
        self.revision += 1

    def plan(self, target_id):
        target = self.targets.get(target_id)
        if not target or self.source == "unknown" or target_id == self.source:
            return None
        geometry = target["geometry"].copy()
        view = target["gs_navigation"]["geometry"].copy()
        turn, distance = target["turn_deg"], target["distance_cm"]
        if self.pose is not None:
            local_pose, gs_pose = self.pose
            geometry.update(local_pose)
            view.update(gs_pose)
            up = geometry["up"]
            up = [value / math.hypot(*up) for value in up]
            delta = subtract(geometry["stop"], geometry["start"])
            delta = [value - dot(delta, up) * axis for value, axis in zip(delta, up)]
            distance = math.hypot(*delta) * self.scale
            if distance < 0.1:
                return None
            heading = subtract(geometry["front"], geometry["start"])
            turn = math.degrees(math.atan2(dot(cross(heading, delta), up), dot(heading, delta)))

        preview = route_actions(turn, distance, self.level)
        turn_rate = self.right_rate if turn < 0 else self.left_rate
        timed = None
        if (not distance or self.forward_rate) and (not turn or turn_rate):
            timed = timed_actions(turn, distance, self.level, self.forward_rate, turn_rate)
            if any(not math.isfinite(step[3]) for step in timed):
                timed = None
        return {
            "turn_deg": turn, "distance_cm": distance, "geometry": geometry, "gs_geometry": view,
            "live_ready": bool(timed), "preview": preview, "timed": timed,
        }

    def finish(self, target_id, route):
        poses = []
        for geometry in (route["geometry"], route["gs_geometry"]):
            poses.append({
                "start": geometry["stop"],
                "front": front_at(geometry["start"], geometry["stop"], geometry["front"]),
            })
        self.edit_pose(target_id, poses)

    def plan_home(self):
        """Plan a straight leg back to the pose recorded at start."""
        if self.pose is None or self.source in ("unknown", "start"):
            return None
        local_home = self.scene.get("geometry")
        gs_home = (self.scene.get("gs_navigation") or {}).get("geometry")
        if not local_home or not gs_home:
            return None
        move = self._route_between(local_home, self.pose[0])
        if move is None:
            return None
        turn, distance = move
        preview = route_actions(turn, distance, self.level)
        turn_rate = self.right_rate if turn < 0 else self.left_rate
        timed = None
        if (not distance or self.forward_rate) and (not turn or turn_rate):
            timed = timed_actions(turn, distance, self.level, self.forward_rate, turn_rate)
            if any(not math.isfinite(step[3]) for step in timed):
                timed = None
        return {
            "turn_deg": turn, "distance_cm": distance,
            "geometry": local_home, "gs_geometry": gs_home,
            "live_ready": bool(timed), "preview": preview, "timed": timed, "home": True,
        }

    def finish_home(self):
        local_home = self.scene.get("geometry")
        gs_home = (self.scene.get("gs_navigation") or {}).get("geometry")
        if not local_home or not gs_home:
            self.edit_pose("unknown")
            return
        self.edit_pose("start", [
            {"start": local_home["start"], "front": local_home["front"]},
            {"start": gs_home["start"], "front": gs_home["front"]},
        ])

    def _route_between(self, home, pose):
        up = home["up"]
        up = [value / math.hypot(*up) for value in up]
        heading = subtract(pose["front"], pose["start"])
        delta = subtract(home["start"], pose["start"])
        delta = [value - dot(delta, up) * axis for value, axis in zip(delta, up)]
        distance = math.hypot(*delta) * self.scale
        if distance < 0.1:
            return None
        turn = math.degrees(math.atan2(dot(cross(heading, delta), up), dot(heading, delta)))
        return turn, distance

    def status(self):
        routes = {}
        for target_id in self.targets:
            route = self.plan(target_id)
            if route:
                routes[target_id] = {key: value for key, value in route.items() if key not in ("preview", "timed")}
        return {"source": self.source, "revision": self.revision, "routes": routes}


class AutoSceneNavigation(SceneNavigation):
    """Replan each leg on the new scene's observed, footprint-inflated floor grid."""

    def __init__(self, scene, level, forward_rate, left_rate, right_rate):
        super().__init__(scene, level, forward_rate, left_rate, right_rate)
        self.grid = scene["navigation_grid"]
        self.initial_pose = scene["geometry"]
        self._status_cache = {}
        self._planning_lock = Lock()
        self.scene_invalidated=False

    def plan_snapshot(self, target_id, state):
        snapshot = copy.copy(self)
        snapshot.source, snapshot.revision, snapshot.pose = state
        return snapshot.plan(target_id)

    def status(self, state=None):
        source, revision, pose = state or (self.source, self.revision, self.pose)
        # This lock is deliberately independent of the gateway's motion/stop lock.
        with self._planning_lock:
            cached = self._status_cache.get(revision)
            if cached is not None:
                return cached
            routes = {}
            for target_id in self.targets:
                route = self.plan_snapshot(target_id, (source, revision, pose))
                if route:
                    routes[target_id] = {key: value for key, value in route.items() if key not in ("preview", "timed")}
            result = {"source": source, "revision": revision, "routes": routes,
                      "needs_scene_refresh":self.scene_invalidated}
            self._status_cache.clear()
            self._status_cache[revision] = result
            return result

    def plan(self, target_id):
        from auto_navigation_geometry import plan_grid_route

        target = self.targets.get(target_id)
        if not target or self.source == "unknown" or target_id == self.source:
            return None
        current = self.pose[0] if self.pose else self.initial_pose
        if target.get("task")=="contact":
            from contact_navigation import plan_contact_route
            spec=target["contact_plan"]
            route=plan_contact_route(self.grid,current["start"],current["front"],spec["approach_stop"],
                                     target["geometry"]["target"],spec["target_cells"],spec["gap_cm"],
                                     spec["overlap_cm"],spec["direction"])
        else:
            route = plan_grid_route(self.grid, current["start"], current["front"], target["geometry"]["stop"])
        if route is None:
            return None
        route["geometry"]["target"] = target["geometry"]["target"]
        route.pop("path", None)
        preview, timed = [], []
        calibrated = True
        for leg in route["legs"]:
            angle, distance = leg["turn_deg"], leg["distance_cm"]
            preview.extend(route_actions(angle, distance, self.level))
            rate = self.right_rate if angle < 0 else self.left_rate
            if (angle and not rate) or (distance and not self.forward_rate):
                calibrated = False
            elif calibrated:
                timed.extend(timed_actions(angle, distance, self.level, self.forward_rate, rate))
        if not preview:
            return None
        geometry = route["geometry"]
        route["gs_geometry"] = {key: [-value[0], -value[1], value[2]] for key, value in geometry.items()}
        route["gs_geometry"]["waypoints"] = [[-p[0], -p[1], p[2]] for p in route["waypoints"]]
        calibrated = calibrated and all(math.isfinite(step[3]) and step[3] > 0 for step in timed)
        route.update(preview=preview, timed=timed if calibrated else None, live_ready=calibrated)
        return route

    def finish(self, target_id, route):
        if route.get("contact_target"):
            self.scene_invalidated=True
            self.edit_pose("unknown")
            self._status_cache.clear()
            return
        path = route["waypoints"]
        if len(path) < 2:
            self.edit_pose("unknown")
            return
        final = path[-1]
        length = math.hypot(*subtract(route["geometry"]["front"], route["geometry"]["start"]))
        delta = subtract(final, path[-2])
        distance = math.hypot(*delta)
        if not distance or not length:
            self.edit_pose("unknown")
            return
        front = [value + length * axis / distance for value, axis in zip(final, delta)]
        local = {"start": final, "front": front}
        viewed = {key: [-p[0], -p[1], p[2]] for key, p in local.items()}
        self.edit_pose(target_id, [local, viewed])
