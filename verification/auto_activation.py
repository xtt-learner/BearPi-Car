"""Automatic navigation scene integration without board connections."""
import copy
import io
import json
from pathlib import Path
import sys
import tempfile
from threading import Event, Thread
from unittest.mock import patch
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from reconstruction_jobs import ReconstructionJobs, UploadError, stage_photos
from voice_gateway import VoiceGateway
from scene_navigation import AutoSceneNavigation


def scene():
    geometry = dict(start=[1.5, 1.5, 0], front=[1.5, 2.5, 0], up=[0, 0, 1],
                    target=[3.5, 1.5, 0], stop=[3.5, 1.5, 0])
    target = dict(id="cup_1", name="杯子", keywords=["cup"], geometry=geometry,
                  web_ready=True, turn_deg=-90, distance_cm=2,
                  gs_navigation={"geometry": geometry, "cup_outline": [[3, 1, 0], [4, 1, 0], [4, 2, 0]]})
    grid = dict(version=1, origin=[0, 0, 0], basis_u=[1, 0, 0], basis_v=[0, 1, 0], up=[0, 0, 1],
                cm_per_scene_unit=1, cell_cm=1, width=5, height=5,
                blocked=[[False] * 5 for _ in range(5)], start=geometry["start"], front=geometry["front"])
    return dict(name="自动场景", calibration={"state": "ready"}, targets=[target], geometry=geometry,
                cm_per_scene_unit=1, navigation_grid=grid, auto_generated=True)


class ActivationTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.gateway = VoiceGateway(7, 10, 20, 20, None, post=self.sent.append)
        self.addCleanup(self.gateway.close)

    def test_activation_never_moves_and_disables_old_voice_navigation(self):
        status, payload = self.gateway.activate_scene(scene())
        self.assertEqual(status, 200)
        self.assertEqual(self.sent, [])
        self.assertIsNone(self.gateway.cup_id)
        self.assertEqual(self.gateway.submit(7)[0], 422)
        self.assertEqual(payload["scene_id"], self.gateway.status()["scene_id"])

    def test_missing_and_stale_scene_generation_cannot_drive(self):
        self.gateway.activate_scene(scene())
        old = self.gateway.status()["scene_id"]
        self.gateway.activate_scene(scene())
        self.assertNotEqual(old, self.gateway.status()["scene_id"])
        for scene_id in (None, old):
            code, _ = self.gateway.navigate("cup_1", "0", scene_id=scene_id)
            self.assertEqual(code, 409)
            self.assertEqual(self.gateway.reset_navigation(scene_id)[0], 409)
        self.assertEqual(self.gateway.reset_navigation(self.gateway.scene_id)[0], 200)
        self.assertEqual(self.sent, [])

    def test_calibration_failure_or_no_safe_route_cannot_activate(self):
        for edited in (dict(calibration={"state": "failed"}), dict(targets=[])):
            candidate = scene()
            candidate.update(edited)
            self.assertEqual(self.gateway.activate_scene(candidate)[0], 409)
        self.assertIsNone(self.gateway.navigation)

    def test_busy_motion_prevents_scene_replacement(self):
        # No thread/motor is started; emulate the occupied movement slot.
        self.gateway.worker = object()
        try:
            self.assertEqual(self.gateway.activate_scene(scene())[0], 409)
        finally:
            self.gateway.worker = None
        self.assertEqual(self.sent, [])

    def test_new_route_uses_new_grid_and_preview_only(self):
        gateway = VoiceGateway(None, 0, 0, 20, None)
        self.addCleanup(gateway.close)
        self.assertEqual(gateway.activate_scene(scene())[0], 200)
        snapshot = gateway.status()
        self.assertIn("cup_1", snapshot["navigation"]["routes"])
        self.assertEqual(gateway.navigate("cup_1", str(snapshot["navigation"]["revision"]),
                                          scene_id=snapshot["scene_id"])[0], 202)
        with gateway.lock:
            worker = gateway.worker
        if worker is not None:
            worker.join(2)
            self.assertFalse(worker.is_alive())
        self.assertEqual(gateway.status()["state"], "previewed")

    def test_final_heading_keeps_axle_to_front_length_for_next_leg(self):
        navigation = AutoSceneNavigation(scene(), 20, None, None, None)
        navigation.finish("cup_1", {"geometry": scene()["geometry"],
                                    "waypoints": [[1.5, 1.5, 0], [1.5, 2.5, 0], [3.5, 2.5, 0]]})
        self.assertEqual(navigation.pose[0]["front"], [4.5, 2.5, 0])

    def test_slow_status_planning_does_not_hold_stop_lock(self):
        self.gateway.activate_scene(scene())
        entered, release, stopped = Event(), Event(), Event()
        original = self.gateway.navigation.plan_snapshot

        def slow(*args):
            entered.set()
            release.wait(3)
            return original(*args)

        with patch.object(self.gateway.navigation, "plan_snapshot", side_effect=slow):
            reader = Thread(target=self.gateway.status)
            reader.start()
            self.assertTrue(entered.wait(2))
            stopper = Thread(target=lambda: (self.gateway.submit(24), stopped.set()))
            stopper.start()
            try:
                self.assertTrue(stopped.wait(0.5), "A* must not block stop dispatch")
            finally:
                release.set()
                reader.join(3)
                stopper.join(3)

    def test_stop_invalidates_navigation_request_still_being_planned(self):
        self.gateway.activate_scene(scene())
        entered, release = Event(), Event()
        original = self.gateway.navigation.plan_snapshot
        replies = []

        def slow(*args):
            entered.set()
            release.wait(3)
            return original(*args)

        with patch.object(self.gateway.navigation, "plan_snapshot", side_effect=slow):
            planner = Thread(target=lambda: replies.append(self.gateway.navigate("cup_1", "0", self.gateway.scene_id)))
            planner.start()
            self.assertTrue(entered.wait(2))
            try:
                self.assertEqual(self.gateway.submit(24)[0], 202)
            finally:
                release.set()
                planner.join(3)
        self.assertEqual(replies[0][0], 409)
        self.assertNotIn("arm", self.sent)


class AutomaticJobTests(unittest.TestCase):
    def test_restart_restores_completed_upload_with_semantic_targets(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory) / ("a" * 32)
            workspace.mkdir()
            (workspace / "inputs.json").write_text(json.dumps({"name": "new photos", "images": {"1.jpg": "1.jpg"}}))
            (workspace / "result.json").write_text(json.dumps({"points": 20, "registered": 2}))
            (workspace / "scene.ply").write_text("ply\n")
            (workspace / "semantic_scene.json").write_text(json.dumps(scene()))
            state = ReconstructionJobs(Path(directory), "cpu").status()
            self.assertEqual(state["state"], "completed")
            self.assertEqual(state["id"], "a" * 32)
            self.assertEqual(state["semantic_scene"]["targets"][0]["id"], "cup_1")
            self.assertNotIn("navigation_grid", state["semantic_scene"])

    def test_upload_validates_automatic_calibration_settings(self):
        for key, value in (("auto_targets", "yes"), ("marker_size_cm", 0), ("car_width_cm", float("nan")),
                           ("car_length_cm",0),("car_shape","ellipse"),("table_support_mode","anywhere"),
                           ("cup_action","ignore_all_obstacles")):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as directory:
                manifest = dict(name="桌面", photos=[dict(name="a.jpg", size=8), dict(name="b.jpg", size=8)])
                manifest[key] = value
                data = json.dumps(manifest).encode()
                with self.assertRaises(UploadError):
                    stage_photos(Path(directory), io.BytesIO(data + b"\xff\xd8\xff12345" * 2), len(data), len(data) + 16)

    def test_scene_loader_does_not_accept_traversal_or_incomplete_job(self):
        with tempfile.TemporaryDirectory() as directory:
            jobs = ReconstructionJobs(Path(directory), "cpu")
            for name in ("../other", "a" * 32, "../../result.json"):
                with self.assertRaises(UploadError):
                    jobs.scene_for(name)


if __name__ == "__main__":
    unittest.main()
