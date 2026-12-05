"""Square chassis motion checks against raw table and obstacle cells."""
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))


class RectangleNavigation(unittest.TestCase):
    def grid(self):
        observed = np.zeros((50, 50), bool)
        observed[:, 15:35] = True  # 20cm corridor: a 17cm square fits straight.
        return dict(origin=[0, 0, 0], basis_u=[1, 0, 0], basis_v=[0, 1, 0], up=[0, 0, 1],
                    cm_per_scene_unit=1., cell_cm=1., width=50, height=50,
                    observed=observed.tolist(), occupied=np.zeros_like(observed).tolist(),
                    vehicle=dict(shape='rectangle', width_cm=17., length_cm=17., margin_cm=.5))

    def test_square_can_drive_straight_without_requiring_circumcircle_width(self):
        from vehicle_footprint import plan_rectangle_route
        route = plan_rectangle_route(self.grid(), [25, 15, 0], [25, 16, 0], [25, 26, 0])
        self.assertIsNotNone(route)
        self.assertAlmostEqual(route['distance_cm'], 11)
        self.assertAlmostEqual(route['turn_deg'], 0)

    def test_square_rotation_checks_swept_corners(self):
        from vehicle_footprint import rectangle_motion_clear
        grid = self.grid()
        # The initial and final 90deg poses fit, but the intermediate corners do not.
        self.assertFalse(rectangle_motion_clear(grid, [25, 20], np.pi/2, 0, [25, 20]))

    def test_real_obstacle_and_unknown_floor_are_not_cleared_for_a_near_target(self):
        from vehicle_footprint import plan_rectangle_route
        for layer in ('occupied', 'observed'):
            grid = self.grid()
            grid[layer][20][25] = layer == 'occupied'
            self.assertIsNone(plan_rectangle_route(grid, [25, 15, 0], [25, 16, 0], [25, 26, 0]))

    def test_fully_observed_turn_and_short_approach(self):
        from vehicle_footprint import plan_rectangle_route
        grid = self.grid()
        grid['observed'] = np.ones((50, 50), bool).tolist()
        route = plan_rectangle_route(grid, [25, 25, 0], [25, 26, 0], [28, 27, 0])
        self.assertIsNotNone(route)
        self.assertAlmostEqual(route['distance_cm'], np.sqrt(13))
        np.testing.assert_allclose(route['geometry']['stop'], [28, 27, 0])

    def test_near_target_can_be_approached_straight_without_turning_toward_center(self):
        from auto_scene_targets import route_to_instance
        grid = self.grid()
        cal = dict(geometry=dict(start=[25,20,0],front=[25,21,0],up=[0,0,1]),
                   cm_per_scene_unit=1.,car_width_cm=17.,vehicle=grid['vehicle'])
        points = np.array([[27,35,1],[29,35,1],[27,37,1],[29,37,1]])
        route = route_to_instance(cal,grid,points)
        self.assertIsNotNone(route)
        self.assertAlmostEqual(route['turn_deg'],0)
        self.assertAlmostEqual(route['distance_cm'],4.5)


if __name__ == '__main__': unittest.main()
