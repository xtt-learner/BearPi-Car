"""Synthetic checks for automatic semantic association; no model weights required."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from auto_scene_targets import associate_instances, automatic_scene


class Associations(unittest.TestCase):
    def test_one_view_car_label_can_match_verified_chassis_geometry(self):
        from auto_scene_targets import confirmed_car_points
        xyz={0:np.array([8.7,2,2]),1:np.array([8.6,6,2]),2:np.array([12.,0,2])}
        detections=[dict(label='robot car',view='a',point_ids=set(xyz),car_part=False)]
        cal=dict(geometry=dict(start=[0,0,0],front=[0,1,0],up=[0,0,1]),cm_per_scene_unit=1.,
                 vehicle=dict(shape='rectangle',width_cm=17.,length_cm=17.))
        self.assertEqual(confirmed_car_points([],detections,xyz,cal),{0,1})

    def test_connected_car_tracks_outside_nominal_square_are_self_not_obstacles(self):
        from auto_scene_targets import confirmed_car_points
        xyz={i:np.array([8.6,y,2.]) for i,y in enumerate((8.5,9.2,9.9,10.6,11.3,12.))}
        xyz[6]=np.array([12.,12.,2.])  # disconnected false car detection
        xyz[7]=np.array([8.6,12.5,2.]) # independently localized cup touching the car mask
        cal=dict(geometry=dict(start=[0,0,0],front=[0,1,0],up=[0,0,1]),
                 cm_per_scene_unit=1.,vehicle=dict(shape='rectangle',width_cm=17.,length_cm=17.))
        detection=dict(view='a',label='robot car',point_ids=set(xyz))
        objects=[dict(label='cup',point_ids={7})]
        self.assertEqual(confirmed_car_points(objects,[detection],xyz,cal),set(range(6)))

    def test_car_identity_survives_overlapping_car_cup_and_box_labels(self):
        from auto_scene_targets import confirmed_car_points
        xyz={i:np.array([9.,float(i)*2,1.]) for i in range(4)}
        detections=[dict(label='robot car',view='a',point_ids={0,1},car_part=False),
                    dict(label='robot car',view='b',point_ids={0,1,2,3},car_part=False)]
        cal=dict(geometry=dict(start=[0,0,0],front=[0,1,0],up=[0,0,1]),cm_per_scene_unit=1.,
                 vehicle=dict(shape='rectangle',width_cm=17.,length_cm=17.))
        self.assertEqual(confirmed_car_points([],detections,xyz,cal),set(xyz))
        self.assertEqual(confirmed_car_points([],detections[:1],xyz,cal),set())

    def test_marker_plane_uses_all_corners_without_amplifying_small_warp(self):
        from auto_scene_targets import marker_display_pose
        corners=np.array([[-.5,.5,.02],[.5,.5,-.02],[.5,-.5,.02],[-.5,-.5,-.02]])
        pose=marker_display_pose(corners)
        self.assertEqual(pose['state'],'ready')
        g=pose['geometry'];up=np.array(g['up']);heading=np.array(g['front'])-g['start']
        self.assertAlmostEqual(float(up@heading),0.,places=8)
        self.assertGreater(up[2],0)
        corners[:,2]*=3
        with self.assertRaises(ValueError):marker_display_pose(corners)

    def test_table_support_fills_only_foreground_inside_visible_table_envelope(self):
        from auto_scene_targets import table_support_mask
        floor=np.ones((40,40),bool);foreground=np.zeros_like(floor)
        floor[12:20,12:20]=False;foreground[12:20,12:20]=True
        floor[25:28,25:28]=False  # unexplained hole stays unknown
        floor[:6,:]=False;foreground[:6,3:8]=True  # beyond the visible envelope stays unknown
        support=table_support_mask(floor,foreground)
        self.assertTrue(support[15,15])
        self.assertFalse(support[26,26])
        self.assertFalse(support[2,5])
        self.assertFalse(floor[15,15])  # calibration observations are preserved
        flat=table_support_mask(floor,foreground,mode="flat_tabletop")
        self.assertTrue(flat[26,26])
        self.assertFalse(flat[2,5])
        self.assertFalse(table_support_mask(floor,foreground,mode="observed_only")[15,15])

    def test_semantic_car_surface_is_not_an_obstacle_but_nearby_cup_is_protected(self):
        from auto_scene_targets import confirmed_car_points
        xyz={0:np.array([0.,0,1]),1:np.array([8.7,0,1]),
             2:np.array([8.9,.1,1]),3:np.array([8.9,.2,1]),4:np.array([20.,0,1])}
        instances=[dict(label='robot car',point_ids=[0,1],detection_indices=[0,1]),
                   dict(label='cup',point_ids=[3],detection_indices=[2,3])]
        detections=[dict(label='robot car',view=v,point_ids={0,1},car_part=False) for v in ('a','b')]
        detections += [dict(label='cup',view=v,point_ids={3},car_part=False) for v in ('a','b')]
        cal=dict(geometry=dict(start=[0,0,0],front=[0,1,0],up=[0,0,1]),cm_per_scene_unit=1.,
                 vehicle=dict(shape='rectangle',width_cm=17.,length_cm=17.))
        own=confirmed_car_points(instances,detections,xyz,cal)
        self.assertTrue({0,1,2}<=own)
        self.assertNotIn(3,own)
        self.assertNotIn(4,own)
        # Marker-associated body masks were removed from the target list;
        # they must still be supplied separately for self/obstacle separation.
        marked=[dict(point_ids={0,1},car_part=True)]
        own=confirmed_car_points(instances[1:],detections,xyz,cal,car_detections=marked)
        self.assertTrue({0,1,2}<=own)
        self.assertNotIn(3,own)

    def test_table_calibration_keeps_wide_support_around_dense_feature_cluster(self):
        import tempfile
        from types import SimpleNamespace
        from unittest.mock import patch
        from PIL import Image
        cluster = np.column_stack([np.arange(12) * .01, np.arange(12) % 2 * .01, np.zeros(12)])
        angles = np.arange(10) * 2 * np.pi / 10
        outer = np.column_stack([20 * np.cos(angles), 20 * np.sin(angles), np.zeros(10)])
        points = {i: SimpleNamespace(xyz=p) for i, p in enumerate(np.vstack([cluster, outer]))}
        tracks = [SimpleNamespace(xy=np.array([i + 1, 2]), point3D_id=i,
                                  has_point3D=lambda: True) for i in points]
        views = {i: SimpleNamespace(name=f"{i}.png", camera_id=1, points2D=tracks,
                                   projection_center=lambda i=i: np.array([i * 20., 0, 60.]))
                 for i in (1, 2)}
        model = SimpleNamespace(images=views, points3D=points,
                                cameras={1: SimpleNamespace(width=32, height=32)})
        predictor = SimpleNamespace(device="cpu", segment=lambda image, prompt, *a:
            [("table", .95, [0, 0, 31, 31], np.ones((32, 32), bool))]
            if prompt.endswith("table.") else [])
        corners = np.array([[-2.5, 2.5, 4], [2.5, 2.5, 4], [2.5, -2.5, 4], [-2.5, -2.5, 4]])
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / "images").mkdir()
            for view in views.values():
                Image.new("RGB", (32, 32), "gray").save(folder / "images" / view.name)
            with patch("auto_scene_targets.get_predictor", return_value=predictor), \
                    patch("auto_scene_targets.detect_marker", return_value=None), \
                    patch("auto_scene_targets.triangulate_marker", return_value=(corners, [])), \
                    patch("auto_scene_targets.marker_projections", return_value={}), \
                    patch("auto_scene_targets.floor_projector", return_value=lambda p: np.ones(len(p), bool)), \
                    patch("auto_navigation_geometry.build_navigation_grid", return_value={}):
                scene = automatic_scene(folder, model, {})
        self.assertEqual(scene["calibration"]["state"], "ready", scene["calibration"])
        self.assertEqual(scene["diagnostics"]["table_confirmed_points"], 22)

    def test_marker_reprojection_limit_is_configurable_and_defaults_to_twenty(self):
        from unittest.mock import patch
        from auto_scene_targets import triangulate_marker
        model, observations, square = self.marker_fixture()
        observations = dict(list(observations.items())[:2])
        def fit_corner(model, records, key):
            index = fit_corner.index % 4
            fit_corner.index += 1
            return square[index], {name: 10. for name in records}
        fit_corner.index = 0
        with patch("plan_car_route.triangulate", side_effect=fit_corner):
            info = {}
            actual, _ = triangulate_marker(model, observations, diagnostics=info)
            self.assertTrue(np.allclose(actual, square))
            self.assertEqual(info["max_reprojection_error_px"], 20.)
            with self.assertRaisesRegex(ValueError, "3 像素"):
                triangulate_marker(model, observations, max_reprojection_error_px=3.)
            for invalid in (0, -1, float("nan"), float("inf")):
                with self.assertRaises(ValueError):
                    triangulate_marker(model, observations, max_reprojection_error_px=invalid)

    def test_original_marker_pass_also_uses_subpixel_corners(self):
        import cv2
        from unittest.mock import patch
        from types import SimpleNamespace
        from auto_scene_targets import detect_marker
        quad = np.array([[[10., 10], [50, 10], [50, 50], [10, 50]]], dtype=np.float32)
        methods = []
        def detector(dictionary, params):
            methods.append(params.cornerRefinementMethod)
            return SimpleNamespace(detectMarkers=lambda im: ([quad], np.array([[0]]), []))
        with patch("cv2.aruco.ArucoDetector", side_effect=detector):
            detect_marker(np.full((64, 64, 3), 128, dtype=np.uint8))
        self.assertEqual(methods, [cv2.aruco.CORNER_REFINE_SUBPIX])

    def marker_fixture(self, moved_second_pair=False):
        from types import SimpleNamespace
        class Pose:
            def __init__(self, center):
                self.rotation = np.diag([1., -1., -1.])
                self.translation = -self.rotation @ center
            def matrix(self):
                return np.column_stack([self.rotation, self.translation])
            def __mul__(self, point):
                return self.rotation @ point + self.translation
        camera = SimpleNamespace(width=1000, height=1000,
                                 img_from_cam=lambda xy: np.asarray(xy) * 400 + 500,
                                 cam_from_img=lambda xy: (np.asarray(xy) - 500) / 400)
        square = np.array([[-.5, .5, 1.], [.5, .5, 1.], [.5, -.5, 1.], [-.5, -.5, 1.]])
        views, observations = {}, {}
        for i, center in enumerate(([-2., 0, 6.], [2., 0, 6.], [0., 2, 6.], [0., -2, 6.])):
            pose = Pose(np.asarray(center)); name = f"{i}.png"
            views[i] = SimpleNamespace(name=name, camera_id=1, cam_from_world=pose)
            points = square + ([1., 0, 0] if moved_second_pair and i >= 2 else [0., 0, 0])
            pixels = [camera.img_from_cam((pose * p)[:2] / (pose * p)[2]) for p in points]
            observations[name] = {"image_size": [1000, 1000], "corners": np.asarray(pixels)}
        return SimpleNamespace(images=views, cameras={1: camera}), observations, square

    def test_bad_marker_view_is_automatically_excluded_by_consensus(self):
        from auto_scene_targets import triangulate_marker
        model, observations, expected = self.marker_fixture()
        observations["3.png"]["corners"][0] += [0, 30]
        actual, errors = triangulate_marker(model, observations, max_reprojection_error_px=3.)
        self.assertTrue(np.allclose(actual, expected, atol=1e-5))
        self.assertEqual(set(errors[0]), {"0.png", "1.png", "2.png"})
        diagnostics = {}
        triangulate_marker(model, observations, diagnostics=diagnostics, max_reprojection_error_px=3.)
        self.assertEqual(diagnostics["rejected_views"], ["3.png"])

    def test_conflicting_equal_marker_groups_are_not_arbitrarily_accepted(self):
        from auto_scene_targets import triangulate_marker
        model, observations, _ = self.marker_fixture(moved_second_pair=True)
        with self.assertRaises(ValueError):
            triangulate_marker(model, observations)

    def test_marker_detection_tries_contrast_recovery_without_weakening_ids(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from auto_scene_targets import detect_marker
        quad = np.array([[[10., 10], [50, 10], [50, 50], [10, 50]]], dtype=np.float32)
        raw = SimpleNamespace(detectMarkers=lambda im: ([], None, []))
        enhanced = SimpleNamespace(detectMarkers=lambda im: ([quad], np.array([[0]]), []))
        with patch("cv2.aruco.ArucoDetector", side_effect=[raw, enhanced]):
            result = detect_marker(np.full((64, 64, 3), 128, dtype=np.uint8))
        self.assertIsNotNone(result)
        self.assertTrue(np.allclose(result, quad.reshape(4, 2)))
        duplicate = SimpleNamespace(detectMarkers=lambda im: ([quad, quad], np.array([[0], [0]]), []))
        with patch("cv2.aruco.ArucoDetector", side_effect=[raw, duplicate]):
            with self.assertRaisesRegex(ValueError, "重复"):
                detect_marker(np.full((64, 64, 3), 128, dtype=np.uint8))

    def test_scaled_marker_detection_preserves_colmap_pixel_coordinates(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from auto_scene_targets import detect_marker
        empty = SimpleNamespace(detectMarkers=lambda im: ([], None, []))
        quad = np.array([[[50., 50], [100, 50], [100, 100], [50, 100]]], dtype=np.float32)
        scaled = SimpleNamespace(detectMarkers=lambda im: ([quad], np.array([[0]]), []))
        diagnostics = {}
        with patch("cv2.aruco.ArucoDetector", side_effect=[empty, empty, scaled]):
            result = detect_marker(np.full((1200, 1600, 3), 128, dtype=np.uint8), diagnostics)
        self.assertTrue(np.allclose(result, quad.reshape(4, 2) * 2))
        self.assertEqual(diagnostics["method"], "clahe_half")
        self.assertEqual(len(diagnostics["attempts"]), 3)

    def test_recovery_never_substitutes_a_different_marker_id(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        from auto_scene_targets import detect_marker
        quad = np.array([[[10., 10], [50, 10], [50, 50], [10, 50]]], dtype=np.float32)
        wrong = SimpleNamespace(detectMarkers=lambda im: ([quad], np.array([[17]]), []))
        with patch("cv2.aruco.ArucoDetector", return_value=wrong):
            self.assertIsNone(detect_marker(np.full((64, 64, 3), 128, dtype=np.uint8)))

    def test_car_display_pose_does_not_require_a_table_plane(self):
        import auto_scene_targets as module
        self.assertTrue(hasattr(module, "marker_display_pose"))
        corners = np.array([[-1., 1, 5], [1, 1, 5], [1, -1, 5], [-1, -1, 5]])
        pose = module.marker_display_pose(corners)
        self.assertEqual(pose["state"], "ready")
        self.assertTrue(np.allclose(pose["geometry"]["start"], [0, 0, 5]))
        self.assertTrue(np.allclose(pose["geometry"]["front"], [0, 2, 5]))
        self.assertNotIn("cm_per_scene_unit", pose)
        with self.assertRaises(ValueError):
            module.marker_display_pose(corners * [1, .1, 1])

    def test_earbud_case_prompt_does_not_merge_cables_into_the_case(self):
        import auto_scene_targets as module
        self.assertEqual(module.canonical_label("earphone case"), "earbud case")
        self.assertEqual(module.canonical_label("earbuds earbud case"), "earbud case")
        self.assertNotEqual(module.canonical_label("case"), "earbud case")
        case = np.zeros((32, 32), bool)
        case[1:10, 1:10] = True
        cables = np.zeros_like(case)
        cables[20:30, 20:30] = True
        broad = [("headphones", .7, [1, 1, 10, 10], case),
                 ("headphones", .6, [20, 20, 30, 30], cables)]
        focused = [("earphone case", .5, [1, 1, 10, 10], case),
                   ("earbud case", .4, [1, 1, 10, 10], case),
                   ("earbuds", .5, [20, 20, 30, 30], cables)]
        merged = module.merge_earbud_detections(broad, focused)
        self.assertEqual([module.canonical_label(d[0]) for d in merged], ["headphones", "earbud case"])

    def test_marker_covered_by_car_cup_is_not_a_standalone_target(self):
        import auto_scene_targets as module
        self.assertTrue(hasattr(module, "mask_contains_car_marker"))
        marker = np.array([[8, 8], [12, 8], [12, 12], [8, 12]])
        car_cup = np.zeros((32, 32), bool)
        car_cup[5:17, 5:17] = True
        separate_cup = np.zeros_like(car_cup)
        separate_cup[20:30, 20:30] = True
        self.assertTrue(module.mask_contains_car_marker(car_cup, marker))
        self.assertFalse(module.mask_contains_car_marker(separate_cup, marker))
        self.assertFalse(module.mask_contains_car_marker(car_cup, None))
        # Merely touching the marker is insufficient evidence of a car part.
        corner_only = np.zeros_like(car_cup)
        corner_only[8, 8] = True
        self.assertFalse(module.mask_contains_car_marker(corner_only, marker))

    def test_focused_mug_recovery_merges_bottle_alias_without_duplicate_masks(self):
        import auto_scene_targets as module
        self.assertTrue(hasattr(module, "merge_cup_detections"))
        mask = np.zeros((32, 32), bool)
        mask[4:14, 4:14] = True
        other = np.zeros_like(mask)
        other[20:30, 20:30] = True
        broad = [("bottle", .7, [4, 4, 14, 14], mask),
                 ("bottle", .8, [20, 20, 30, 30], other)]
        focused = [("travel mug", .65, [4, 4, 14, 14], mask),
                   ("cup mug travel mug", .4, [4, 4, 14, 14], mask)]
        merged = module.merge_cup_detections(broad, focused)
        self.assertEqual([module.canonical_label(d[0]) for d in merged].count("cup"), 1)
        self.assertEqual([module.canonical_label(d[0]) for d in merged].count("bottle"), 1)
        self.assertEqual(len(merged), 2)
        self.assertTrue(any(d[0] == "bottle" and np.array_equal(d[3], other) for d in merged))

    def test_floor_prompt_is_a_whole_class_not_a_wordpiece_suffix(self):
        from auto_scene_targets import detection_prompt, canonical_label
        prompt = detection_prompt()
        self.assertIn("table.", prompt)
        self.assertNotIn("tabletop", prompt)
        self.assertEqual(canonical_label("table"), "tabletop")
        self.assertNotEqual(canonical_label("##op"), "tabletop")

    def test_offline_predictor_passes_only_local_snapshot_paths(self):
        from types import SimpleNamespace
        from unittest.mock import patch
        from segment_tabletop import TabletopPredictor, DETECTOR, SEGMENTER
        calls, snapshots = [], []
        class Factory:
            @classmethod
            def from_pretrained(cls, path, **options):
                calls.append((path, options))
                return cls()
            def to(self, device):
                return self
            def eval(self):
                return self
        def snapshot(repo_id, **options):
            snapshots.append((repo_id, options))
            return "C:/local-cache/" + repo_id.split("/")[-1]
        fake_transformers = SimpleNamespace(AutoModelForZeroShotObjectDetection=Factory,
                                            AutoProcessor=Factory, Sam2Model=Factory, Sam2Processor=Factory)
        with patch.dict(sys.modules, {"transformers": fake_transformers,
                                      "torch": SimpleNamespace(cuda=SimpleNamespace(is_available=lambda: False)),
                                      "huggingface_hub": SimpleNamespace(snapshot_download=snapshot)}):
            predictor = TabletopPredictor("auto", local_files_only=True)
        self.assertEqual(predictor.device, "cpu")
        self.assertEqual(snapshots, [(DETECTOR, {"local_files_only": True}),
                                     (SEGMENTER, {"local_files_only": True})])
        self.assertEqual(len(calls), 4)
        self.assertTrue(all(path.startswith("C:/local-cache/") for path, options in calls))
        self.assertTrue(all(options["local_files_only"] for path, options in calls))

    def test_same_class_instances_remain_separate(self):
        xyz = {i: np.array([i % 3, i // 3, 0.1]) for i in range(12)}
        detections = [dict(view=v, label="cup", point_ids=set(range(a, a + 6)), score=.9)
                      for v in ("a", "b") for a in (0, 6)]
        instances, _ = associate_instances(detections, xyz)
        self.assertEqual(len(instances), 2)
        self.assertTrue(set(instances[0]["point_ids"]).isdisjoint(instances[1]["point_ids"]))

    def test_one_view_never_creates_3d_target(self):
        xyz = {i: np.array([i, 0, 0]) for i in range(8)}
        instances, unlocalized = associate_instances([
            dict(view="a", label="cup", point_ids=set(xyz), score=.9)], xyz)
        self.assertFalse(instances)
        self.assertEqual(len(unlocalized), 1)

    def test_two_consistent_views_survive_a_third_views_wrong_class(self):
        xyz = {i: np.array([i % 3, i // 3, .1]) for i in range(6)}
        detections = [dict(view=v, label=label, point_ids=set(xyz), score=.9)
                      for v, label in (("a", "earbud case"), ("b", "earbud case"), ("c", "cup"))]
        instances, unlocalized = associate_instances(detections, xyz)
        self.assertEqual(len(instances), 1)
        self.assertEqual(instances[0]["label"], "earbud case")
        self.assertEqual(instances[0]["views"], ["a", "b"])
        self.assertEqual(len(unlocalized), 1)

    def test_equally_supported_conflicting_classes_do_not_duplicate_a_target(self):
        xyz = {i: np.array([i % 3, i // 3, .1]) for i in range(6)}
        detections = [dict(view=v, label=label, point_ids=set(xyz), score=.9)
                      for v, label in (("a", "earbud case"), ("b", "earbud case"),
                                       ("c", "cup"), ("d", "cup"))]
        instances, unlocalized = associate_instances(detections, xyz)
        self.assertFalse(instances)
        self.assertEqual(len(unlocalized), 4)

    def test_ambiguous_same_view_masks_reject_tracks(self):
        xyz = {i: np.array([i, i % 2, 0]) for i in range(8)}
        instances, _ = associate_instances([
            dict(view=v, label="cup", point_ids=set(xyz), score=.9)
            for v in ("a", "a", "b")], xyz)
        self.assertFalse(instances)

    def test_empty_scene_does_not_fabricate_car_pose(self):
        import tempfile
        from unittest.mock import patch
        class EmptyModel:
            images = {}
            points3D = {}
        with tempfile.TemporaryDirectory() as folder:
            with patch("auto_scene_targets.get_predictor", side_effect=RuntimeError("weights absent")):
                scene = automatic_scene(Path(folder), EmptyModel(), {})
        self.assertIsNone(scene["geometry"])
        self.assertEqual(scene["calibration"]["state"], "failed")
        self.assertFalse(scene["targets"])
        self.assertFalse(scene["web_ready"])

    def test_localized_without_marker_is_view_only(self):
        import tempfile
        from types import SimpleNamespace
        from unittest.mock import patch
        from PIL import Image
        points = {i: SimpleNamespace(xyz=np.array([i % 3, i // 3, .1])) for i in range(6)}
        tracks = [SimpleNamespace(xy=np.array([i % 3 + 2, i // 3 + 2]), point3D_id=i,
                                  has_point3D=lambda: True) for i in points]
        views = {i: SimpleNamespace(name=f"{i}.png", camera_id=1, points2D=tracks) for i in (1, 2)}
        model = SimpleNamespace(images=views, points3D=points,
                                cameras={1: SimpleNamespace(width=16, height=16)})
        predictor = SimpleNamespace(device="cpu", segment=lambda *a: [
            ("cup", .95, [0, 0, 15, 15], np.ones((16, 16), dtype=bool))])
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / "images").mkdir()
            for view in views.values():
                Image.new("RGB", (16, 16), "blue").save(folder / "images" / view.name)
            with patch("auto_scene_targets.get_predictor", return_value=predictor), \
                    patch("auto_scene_targets.detect_marker", return_value=None):
                scene = automatic_scene(folder, model, {})
            self.assertTrue((folder / "semantic_scene.json").is_file())
            self.assertEqual(len(list((folder / "semantics").glob("*/overlay.jpg"))), 2)
            import json
            metadata = json.loads((folder / "semantics/view_0000/results.json").read_text(encoding="utf-8"))
            self.assertEqual([p["prompt"] for p in metadata["inference_passes"]][-2:],
                             ["cup. mug. travel mug.", "earphone case."])
            with patch("auto_scene_targets.get_predictor",side_effect=AssertionError("cached replay must not load weights")), \
                    patch("auto_scene_targets.detect_marker",return_value=None):
                replay=automatic_scene(folder,model,{},reuse_masks=True)
            self.assertEqual(replay["diagnostics"]["recognition_source"],"cached_masks")
            self.assertEqual(replay["targets"][0]["point_count"],scene["targets"][0]["point_count"])
            self.assertEqual(len(list((folder/"semantics").glob("*/overlay.jpg"))),2)
        self.assertEqual(len(scene["targets"]), 1)
        target = scene["targets"][0]
        self.assertEqual(target["id"], "blue_cup")
        self.assertEqual(target["status"], "needs_calibration")
        self.assertEqual(set(target["geometry"]), {"target"})
        self.assertNotIn("turn_deg", target)
        self.assertIn("unavailable_reason", target)
        self.assertIsNone(scene["geometry"])

    def test_scene_retains_standalone_cup_but_excludes_marked_car_cup(self):
        import tempfile
        from types import SimpleNamespace
        from unittest.mock import patch
        from PIL import Image
        points = {i: SimpleNamespace(xyz=np.array([i % 3, i // 3, .1])) for i in range(6)}
        tracks = [SimpleNamespace(xy=np.array([i % 3 + 2, i // 3 + 2]), point3D_id=i,
                                  has_point3D=lambda: True) for i in points]
        views = {i: SimpleNamespace(name=f"{i}.png", camera_id=1, points2D=tracks) for i in (1, 2)}
        model = SimpleNamespace(images=views, points3D=points,
                                cameras={1: SimpleNamespace(width=32, height=32)})
        separate = np.zeros((32, 32), bool)
        separate[1:10, 1:10] = True
        body_cup = np.zeros_like(separate)
        body_cup[18:30, 18:30] = True
        predictor = SimpleNamespace(device="cpu", segment=lambda *a: [
            ("cup", .95, [1, 1, 10, 10], separate),
            ("cup", .9, [18, 18, 30, 30], body_cup)])
        marker = np.array([[20., 20], [25, 20], [25, 25], [20, 25]])
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            (folder / "images").mkdir()
            for view in views.values():
                Image.new("RGB", (32, 32), "blue").save(folder / "images" / view.name)
            with patch("auto_scene_targets.get_predictor", return_value=predictor), \
                    patch("auto_scene_targets.detect_marker", return_value=marker):
                scene = automatic_scene(folder, model, {})
        self.assertEqual(len(scene["targets"]), 1)
        self.assertEqual(scene["targets"][0]["point_count"], 6)
        self.assertEqual(len(scene["semantics"]["excluded_car_parts"]), 2)
        self.assertFalse(scene["semantics"]["unlocalized"])
        self.assertEqual(scene["calibration"]["state"], "failed")

    def test_printable_svg_has_exact_scale_and_detectable_code(self):
        import xml.etree.ElementTree as ET
        import cv2
        from PIL import Image, ImageDraw
        svg = Path(__file__).resolve().parents[1] / "docs/media/navigation-marker-0-50mm.svg"
        root = ET.fromstring(svg.read_text(encoding="utf-8"))
        self.assertEqual(root.attrib["width"], "90mm")
        image = Image.new("RGB", (900, 1120), "white")
        drawing = ImageDraw.Draw(image)
        rectangles = list(root.iter("{http://www.w3.org/2000/svg}rect"))[1:]
        for rect in rectangles:
            x, y, w, h = [float(rect.attrib[key]) * 10 for key in ("x", "y", "width", "height")]
            drawing.rectangle([round(x), round(y), round(x + w) - 1, round(y + h) - 1], fill="black")
        from auto_scene_targets import detect_marker
        marker = detect_marker(image)
        self.assertIsNotNone(marker)
        self.assertTrue(np.allclose(marker, [[200, 270], [699, 270], [699, 769], [200, 769]], atol=1))
        self.assertAlmostEqual(max(float(r.attrib["x"]) + float(r.attrib["width"]) for r in rectangles) -
                               min(float(r.attrib["x"]) for r in rectangles), 50., places=8)
        # Duplicate ID 0 is never silently accepted as a car pose.
        image2 = Image.new("RGB", (1800, 1120), "white")
        image2.paste(image, (0, 0))
        image2.paste(image, (900, 0))
        with self.assertRaisesRegex(ValueError, "重复"):
            detect_marker(image2)

    def test_marker_triangulates_across_registered_views(self):
        from types import SimpleNamespace
        from auto_scene_targets import triangulate_marker
        class Pose:
            def __init__(self, center):
                self.rotation = np.diag([1., -1., -1.])
                self.translation = -self.rotation @ center
            def matrix(self):
                return np.column_stack([self.rotation, self.translation])
            def __mul__(self, point):
                return self.rotation @ point + self.translation
        camera = SimpleNamespace(width=1000, height=1000,
                                 img_from_cam=lambda xy: np.asarray(xy) * 400 + 500,
                                 cam_from_img=lambda xy: (np.asarray(xy) - 500) / 400)
        expected = np.array([[-.5, .5, 1.], [.5, .5, 1.], [.5, -.5, 1.], [-.5, -.5, 1.]])
        views, observations = {}, {}
        for i, center in enumerate(([-2., 0, 6.], [2., 0, 6.])):
            pose = Pose(np.asarray(center))
            name = f"{i}.png"
            views[i] = SimpleNamespace(name=name, camera_id=1, cam_from_world=pose)
            pixels = []
            for point in expected:
                local = pose * point
                pixels.append(camera.img_from_cam(local[:2] / local[2]))
            observations[name] = {"image_size": [1000, 1000], "corners": np.asarray(pixels)}
        actual, errors = triangulate_marker(SimpleNamespace(images=views, cameras={1: camera}), observations)
        self.assertTrue(np.allclose(actual, expected, atol=1e-6))
        self.assertLess(max(max(e.values()) for e in errors), 1e-6)
        # A blurred code in a third view can still identify the car cup by
        # projection, independently of the support-plane calibration.
        import auto_scene_targets as module
        self.assertTrue(hasattr(module, "marker_projections"))
        views[2] = SimpleNamespace(name="blurred.png", camera_id=1,
                                  cam_from_world=Pose(np.array([0., 0, 6.])))
        projected = module.marker_projections(SimpleNamespace(images=views, cameras={1: camera}), observations)
        self.assertTrue(np.allclose(projected["blurred.png"], [[460, 460], [540, 460], [540, 540], [460, 540]]))
        observations["1.png"]["corners"][0] += [0, 20]
        with self.assertRaisesRegex(ValueError, "3 像素"):
            triangulate_marker(SimpleNamespace(images=views, cameras={1: camera}), observations,
                               max_reprojection_error_px=3.)


if __name__ == "__main__":
    unittest.main()
