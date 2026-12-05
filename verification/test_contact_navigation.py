import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))


class ContactNavigation(unittest.TestCase):
    def grid(self):
        occupied=np.zeros((60,60),bool);occupied[39:42,29:32]=True
        return dict(origin=[0,0,0],basis_u=[1,0,0],basis_v=[0,1,0],up=[0,0,1],
                    cm_per_scene_unit=1.,cell_cm=1.,width=60,height=60,
                    observed=np.ones_like(occupied).tolist(),occupied=occupied.tolist(),
                    vehicle=dict(shape='rectangle',width_cm=17.,length_cm=17.,margin_cm=.5))

    def plan(self,grid):
        from contact_navigation import plan_contact_route
        return plan_contact_route(grid,[30,15,0],[30,16,0],[30,28.5,0],[30,40,1],
                                  [[r,c] for r in range(39,42) for c in range(29,32)])

    def test_contact_extends_approach_and_merges_straight_motor_leg(self):
        grid=self.grid();route=self.plan(grid)
        self.assertIsNotNone(route)
        self.assertAlmostEqual(route['distance_cm'],16.5)
        self.assertAlmostEqual(route['geometry']['stop'][1],31.5)
        self.assertEqual(len(route['legs']),1)
        self.assertTrue(route['contact_target'])
        self.assertTrue(grid['occupied'][39][30])  # global map is not erased

    def test_target_exception_never_removes_other_obstacles_or_unknown_floor(self):
        for layer,value in (('occupied',True),('observed',False)):
            grid=self.grid();grid[layer][40][35]=value
            self.assertIsNone(self.plan(grid))

    def test_cell_shared_with_other_points_is_not_exempted(self):
        from contact_navigation import target_contact_cells
        grid=self.grid();grid['obstacle_cell_counts']=[[39,30,2],[40,30,1]]
        points=np.array([[30.5,39.5,1],[30.5,40.5,1]])
        self.assertEqual(target_contact_cells(grid,points),[[40,30]])

    def contact_scene(self):
        grid=self.grid();route=self.plan(grid)
        target=dict(id='cup',name='杯子',task='contact',geometry=route['geometry'],
                    turn_deg=route['turn_deg'],distance_cm=route['distance_cm'],
                    contact_plan=dict(approach_stop=[30,28.5,0],target_cells=[[r,c] for r in range(39,42) for c in range(29,32)],
                                      gap_cm=2.,overlap_cm=1.,direction=[0,1,0]))
        return dict(calibration=dict(state='ready'),geometry=route['geometry'],navigation_grid=grid,
                    cm_per_scene_unit=1.,targets=[target])

    def test_gateway_executes_contact_endpoint_without_intermediate_stop(self):
        from unittest.mock import patch
        from voice_gateway import VoiceGateway
        sent=[];g=VoiceGateway(None,0,10,20,None,left_rate=20,right_rate=20,post=sent.append)
        g.navigation_rates=(10,20,20)
        try:
            self.assertEqual(g.activate_scene(self.contact_scene())[0],200)
            with patch('voice_gateway.execute') as execute:
                self.assertEqual(g.navigate('cup',str(g.navigation.revision),g.scene_id)[0],202)
                with g.lock:worker=g.worker
                if worker is not None:worker.join(2)
                actions=execute.call_args.args[0]
            self.assertEqual(len(actions),1)
            self.assertAlmostEqual(actions[0][3],1.65)
            self.assertEqual(sent,[])
            self.assertTrue(g.navigation.scene_invalidated)
            self.assertEqual(g.reset_navigation(g.scene_id)[0],409)
        finally:g.close()

    def test_contact_preview_does_not_invalidate_unmoved_scene(self):
        from voice_gateway import VoiceGateway
        g=VoiceGateway(None,0,0,20,None)
        try:
            g.activate_scene(self.contact_scene())
            self.assertEqual(g.navigate('cup',str(g.navigation.revision),g.scene_id)[0],202)
            with g.lock:worker=g.worker
            if worker is not None:worker.join(2)
            self.assertFalse(g.navigation.scene_invalidated)
            self.assertEqual(g.navigation.source,'start')
        finally:g.close()


if __name__=='__main__':unittest.main()
