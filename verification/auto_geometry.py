"""Synthetic, hardware-free checks for metric calibration and conservative paths."""
import importlib.util
import json
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
spec = importlib.util.find_spec("auto_navigation_geometry")
geometry = __import__("auto_navigation_geometry") if spec else None


def fixture(scale=2.0, width=80.0):
    corners = np.array([[-2.5, 2.5, 4], [2.5, 2.5, 4],
                        [2.5, -2.5, 4], [-2.5, -2.5, 4]]) / scale
    xy = np.mgrid[-width / 2:width / 2:17j, -width / 2:width / 2:17j].reshape(2, -1).T
    floor = np.column_stack([xy, np.zeros(len(xy))]) / scale
    cameras = np.array([[20, -20, 60], [-20, 20, 60]]) / scale
    return corners, floor, cameras


class CalibrationChecks(unittest.TestCase):
    def sparse_floor(self):
        # Multi-view floor tracks can be clustered, with a few long baselines.
        # Removing a baseline changes the extrapolated height much more than
        # the uncertainty of the complete fit at the vehicle.
        return np.array([[-6.602,1.542,.028],[-5.708,2.883,.067],
                         [-6.627,1.431,-.005],[-6.627,1.431,-.005],
                         [-5.746,1.575,-.095],[39.816,-.429,.001],
                         [-8.505,-8.433,.009]])

    def test_complete_plane_quality_is_not_replaced_by_a_deleted_baseline(self):
        corners,_,cameras=fixture(scale=1)
        corners+=np.array([10.,4.4,7.65])
        cal=geometry.calibrate_marker(corners,5,self.sparse_floor(),cameras)
        quality=cal['plane_support']
        self.assertGreater(quality['leave_one_out_max_height_change_cm'],.5)
        self.assertLess(quality['height_uncertainty_3sigma_cm'],.2)
        self.assertLess(quality['rms_error_cm'],.05)

    def test_plane_extrapolation_too_far_from_support_still_fails(self):
        corners,_,cameras=fixture(scale=1)
        corners+=np.array([500.,500.,0.])
        with self.assertRaisesRegex(ValueError,'外推|预测|uncertainty'):
            geometry.calibrate_marker(corners,5,self.sparse_floor(),cameras)

    def test_subset_conditioning_depends_on_noise_not_a_fixed_half_centimeter(self):
        corners,_,cameras=fixture()
        floor=np.array([[x,.45*(-1)**i,0] for i,x in enumerate(range(-18,19,6))]+[[0,20,0]],float)/2
        cal=geometry.calibrate_marker(corners,5,floor,cameras)
        self.assertEqual(cal['plane_support']['point_count'],8)

    def test_eight_well_spread_table_points_are_enough_when_plane_is_stable(self):
        corners,_,cameras=fixture()
        floor=np.array([[-20,-20,0],[-20,20,0],[20,-20,0],[20,20,0],
                        [0,-20,0],[0,20,0],[-20,0,0],[20,0,0]],float)/2
        cal=geometry.calibrate_marker(corners,5,floor,cameras)
        self.assertEqual(cal['plane_support']['point_count'],8)
        self.assertLess(cal['plane_support']['leave_one_out_max_angle_deg'],1e-5)
        grid=geometry.build_navigation_grid(cal,floor,[],[lambda p:np.ones(len(p),bool)]*2)
        self.assertTrue(grid)

    def test_plane_supported_by_only_one_offline_anchor_is_unstable(self):
        corners,_,cameras=fixture()
        floor=np.array([[x,0,0] for x in range(-15,16,5)]+[[0,15,0]],float)
        with self.assertRaisesRegex(ValueError,'稳定|stability|支撑'):
            geometry.calibrate_marker(corners,5,floor,cameras)

    def test_fifteen_percent_marker_length_tolerance_matches_display_and_calibration(self):
        from auto_scene_targets import marker_display_pose
        corners, floor, cameras = fixture()
        corners[:, 0] *= 1.26  # 11.5% deviation from the mean side, within 15%.
        self.assertEqual(marker_display_pose(corners)["state"], "ready")
        self.assertGreater(geometry.calibrate_marker(corners, 5, floor, cameras)["cm_per_scene_unit"], 0)
        corners, floor, cameras = fixture()
        corners[:, 0] *= 1.5  # 20% deviation must still fail both paths.
        with self.assertRaises(ValueError):
            marker_display_pose(corners)
        with self.assertRaises(ValueError):
            geometry.calibrate_marker(corners, 5, floor, cameras)

    def setUp(self):
        self.assertIsNotNone(geometry, "automatic navigation geometry is not implemented")

    def test_known_metric_scale_and_axle_projection(self):
        corners, floor, cameras = fixture()
        value = geometry.calibrate_marker(corners, 5, floor, cameras)
        self.assertAlmostEqual(value["cm_per_scene_unit"], 2)
        np.testing.assert_allclose(value["geometry"]["start"], [0, 0, 0], atol=1e-8)
        np.testing.assert_allclose(value["geometry"]["front"], [0, 2.5, 0], atol=1e-8)
        np.testing.assert_allclose(value["geometry"]["up"], [0, 0, 1], atol=1e-8)
        json.dumps(value, allow_nan=False)

    def test_canonical_top_controls_heading_after_rotation(self):
        corners, floor, cameras = fixture()
        corners[:, :2] *= -1
        value = geometry.calibrate_marker(corners, 5, floor, cameras)
        np.testing.assert_allclose(value["geometry"]["front"], [0, -2.5, 0], atol=1e-8)

    def test_arbitrary_world_frame_preserves_metric_heading(self):
        corners, floor, cameras = fixture()
        rotation = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0.]])
        offset = np.array([7, 11, -13])
        transformed = [points @ rotation.T + offset for points in (corners, floor, cameras)]
        value = geometry.calibrate_marker(transformed[0], 5, transformed[1], transformed[2])
        np.testing.assert_allclose(value["geometry"]["start"], offset, atol=1e-8)
        np.testing.assert_allclose(value["geometry"]["up"], [1, 0, 0], atol=1e-8)
        np.testing.assert_allclose(value["geometry"]["front"], offset + [0, 0, 2.5], atol=1e-8)

    def test_invalid_square_plane_and_camera_data_fail_closed(self):
        corners, floor, cameras = fixture()
        broken = corners.copy()
        broken[0, 0] -= 1
        tilted = corners.copy()
        tilted[:, 2] += tilted[:, 1]
        nonplanar = floor.copy()
        nonplanar[:, 2] = np.linspace(-2, 2, len(floor)) ** 2
        for c, f, views in [(broken, floor, cameras), (tilted, floor, cameras),
                            (corners, floor[:3], cameras), (corners, nonplanar, cameras),
                            (corners, floor, cameras[:1])]:
            with self.subTest(corners=c.tolist()):
                with self.assertRaises(ValueError):
                    geometry.calibrate_marker(c, 5, f, views)


class GridChecks(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(geometry, "automatic navigation geometry is not implemented")
        self.corners, self.floor, cameras = fixture()
        self.calibration = geometry.calibrate_marker(self.corners, 5, self.floor, cameras)

    def grid(self, obstacles=(), views=None):
        views = views if views is not None else [lambda p: np.ones(len(p), bool) for _ in range(2)]
        return geometry.build_navigation_grid(self.calibration, self.floor,
                                               np.asarray(obstacles).reshape(-1, 3), views)

    def test_free_floor_route_is_metric_and_json(self):
        grid = self.grid()
        route = geometry.plan_grid_route(grid, [0, 0, 0], [0, 2.5, 0], [0, 12, 0])
        self.assertIsNotNone(route)
        self.assertAlmostEqual(route["distance_cm"], 24)
        self.assertAlmostEqual(route["turn_deg"], 0)
        self.assertEqual(route["geometry"]["stop"], [0, 12, 0])
        json.dumps({"grid": grid, "route": route}, allow_nan=False)

    def test_only_one_observing_view_cannot_open_floor(self):
        with self.assertRaises(ValueError):
            self.grid(views=[lambda p: np.ones(len(p), bool)])
        grid = self.grid(views=[lambda p: np.ones(len(p), bool), lambda p: np.zeros(len(p), bool)])
        self.assertIsNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 10, 0]))

    def test_unknown_strip_blocks_otherwise_open_table(self):
        vote = lambda p: np.abs(p[:, 1] - 5) > 1
        grid = self.grid(views=[vote, vote])
        self.assertIsNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_narrow_observed_corridor_is_not_chassis_clearance(self):
        vote = lambda p: np.abs(p[:, 0]) < 3  # only 12cm, narrower than the car plus margin
        grid = self.grid(views=[vote, vote])
        self.assertIsNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_invalid_visibility_and_oversized_grid_fail_closed(self):
        with self.assertRaises(ValueError):
            self.grid(views=[lambda p: np.ones(len(p)), lambda p: np.ones(len(p), bool)])
        with self.assertRaises(ValueError):
            geometry.build_navigation_grid(self.calibration, self.floor * 100, [],
                                           [lambda p: np.ones(len(p), bool)] * 2)

    def test_obstacle_wall_blocks_after_inflation(self):
        obstacles = [[x, 5, 1] for x in np.arange(-20, 20.1, .4)]
        grid = self.grid(obstacles)
        self.assertIsNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_obstacle_outside_initial_chassis_is_not_erased(self):
        grid = self.grid([[3.5, 0, 1]])  # 7cm from axle, beyond the 6.1cm radius
        self.assertIsNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_body_tracks_ignored_only_inside_initial_footprint(self):
        grid = self.grid([[0, 0, 1], [0, 0, 2]])
        self.assertIsNotNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_initial_body_occlusion_does_not_create_unknown_ring(self):
        visible = lambda p: np.linalg.norm(p[:, :2], axis=1) * 2 > 6.1
        grid = self.grid(views=[visible, visible])
        self.assertIsNotNone(geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 12, 0]))

    def test_replanning_never_moves_blocked_start_to_nearest_free_cell(self):
        grid = self.grid([[8, 0, 1]])
        self.assertIsNone(geometry.plan_grid_route(grid, [8, 0, 0], [8, 1, 0], [0, 12, 0]))
        self.assertIsNone(geometry.plan_grid_route(grid, [200, 0, 0], [200, 1, 0], [0, 12, 0]))

    def test_diagonal_corner_collision_and_los_simplification(self):
        grid = self.grid()
        # A small explicit occupancy patch isolates the planner from image geometry.
        grid.update(origin=[0, 0, 0], cell_cm=2., width=3, height=3,
                    blocked=[[False, True, True], [True, False, False], [True, False, False]])
        self.assertIsNone(geometry.plan_grid_route(grid, [.5, .5, 0], [.5, 1.5, 0], [2.5, 2.5, 0]))

    def test_safe_detour_has_multiple_collision_checked_legs(self):
        grid = self.grid([[0, 7, 1]])
        route = geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 14, 0])
        self.assertIsNotNone(route)
        self.assertGreater(len(route["legs"]), 1)
        self.assertGreater(route["distance_cm"], 28)

    def test_simplified_legs_do_not_cross_blocked_cells(self):
        grid = self.grid([[0, 7, 1]])
        route = geometry.plan_grid_route(grid, [0, 0, 0], [0, 1, 0], [0, 14, 0])
        self.assertIsNotNone(route)
        origin = np.asarray(grid["origin"])
        u, v = np.asarray(grid["basis_u"]), np.asarray(grid["basis_v"])
        for first, second in zip(route["waypoints"], route["waypoints"][1:]):
            # Independent dense sampling checks the public world waypoints.
            world = np.linspace(first, second, 1001)
            cols = np.floor((world - origin) @ u * 2).astype(int)
            rows = np.floor((world - origin) @ v * 2).astype(int)
            self.assertFalse(np.asarray(grid["blocked"])[rows, cols].any())


if __name__ == "__main__":
    unittest.main()
