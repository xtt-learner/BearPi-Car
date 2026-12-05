"""Default live startup is passive until car connection and user commands."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch,MagicMock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import voice_gateway


class LiveStartup(unittest.TestCase):
    def start(self,extra,saved=None,restored=None):
        post=MagicMock();captured=[]
        server=MagicMock();server.__enter__.return_value=server
        setup=MagicMock();setup.read.return_value=saved or {}
        jobs=MagicMock();jobs.scene_for.return_value=(restored,None,None)
        with patch.object(sys,'argv',['voice_gateway.py']+extra), \
                patch.object(voice_gateway,'car_poster',return_value=post) as factory, \
                patch.object(voice_gateway,'load_dashboard_scene',return_value=({'cm_per_scene_unit':1.},None)), \
                patch.object(voice_gateway,'scene_targets',return_value=[]), \
                patch.object(voice_gateway,'ReconstructionJobs',return_value=jobs), \
                patch.object(voice_gateway,'RuntimeSetup',return_value=setup), \
                patch.object(voice_gateway,'ThreadingHTTPServer',return_value=server), \
                patch.object(voice_gateway,'handler_for',side_effect=lambda gateway,*a:captured.append(gateway)):
            voice_gateway.main()
        post.assert_not_called()
        return captured[0],factory.call_count

    def test_saved_rates_and_scene_are_restored_without_motor_activity(self):
        from verification.test_contact_navigation import ContactNavigation
        saved=dict(active_scene_id='a'*32,wheel_level=20,forward_cm_per_sec=4.,
                   left_deg_per_sec=None,right_deg_per_sec=None)
        g,_=self.start([],saved,ContactNavigation().contact_scene())
        self.assertEqual(g.reconstruction_id,'a'*32)
        self.assertTrue(g.navigation.plan('cup')['live_ready'])
        self.assertAlmostEqual(g.navigation.plan('cup')['timed'][0][3],16.5/4.)

    def test_default_is_live_waiting_for_car_without_any_car_request(self):
        g,count=self.start([])
        self.assertEqual(count,1)
        self.assertEqual(g.status()['mode'],'live')
        self.assertEqual(g.status()['car_connection'],'disconnected')
        self.assertEqual(g.navigation_rates,(None,None,None))

    def test_explicit_preview_remains_available_for_software_verification(self):
        g,count=self.start(['--preview'])
        self.assertEqual(count,0)
        self.assertEqual(g.status()['mode'],'preview')

    def test_waiting_for_connection_rejects_motion_without_posting(self):
        post=MagicMock();g=voice_gateway.VoiceGateway(None,0,0,20,None,post=post)
        try:
            g.report_car_connection('disconnected')
            self.assertEqual(g.submit(22)[0],409)
            self.assertEqual(g.status()['state'],'idle')
            post.assert_not_called()
        finally:g.close()


if __name__=='__main__':unittest.main()
