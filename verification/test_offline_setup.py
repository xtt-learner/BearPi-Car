import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))


class OfflineSetup(unittest.TestCase):
    def test_http_setup_and_departure_work_without_external_network(self):
        import json
        from http.server import ThreadingHTTPServer
        from threading import Thread
        from urllib.request import build_opener,ProxyHandler,Request
        from runtime_setup import RuntimeSetup
        from voice_gateway import VoiceGateway,handler_for
        from verification.test_contact_navigation import ContactNavigation
        with TemporaryDirectory() as tmp:
            sent=[];g=VoiceGateway(None,0,0,20,None,post=sent.append)
            g.runtime_setup=RuntimeSetup(Path(tmp)/'setup.json')
            g.activate_scene(ContactNavigation().contact_scene())
            opener=build_opener(ProxyHandler({}))
            with ThreadingHTTPServer(('127.0.0.1',0),handler_for(g)) as server:
                thread=Thread(target=server.serve_forever);thread.start()
                base=f'http://127.0.0.1:{server.server_port}'
                def post(path,data=None,headers=None):
                    request=Request(base+path,data=json.dumps(data).encode() if data is not None else b'',method='POST',
                                    headers=headers or {'X-Car-Setup':'1','Content-Type':'application/json'})
                    with opener.open(request,timeout=3) as r:return json.load(r)
                try:
                    with patch('voice_gateway.check_car_status',return_value={'version':'v13'}):
                        self.assertTrue(post('/setup/check')['online'])
                    with patch('voice_gateway.execute') as execute:
                        post('/setup/pulse',{'action':'forward','wheel_level':20})
                        with g.lock:worker=g.worker
                        if worker:worker.join(2)
                        post('/setup/calibration',{'wheel_level':20,'forward':4.})
                        post('/navigation/reset',headers={'X-Car-Navigate':'reset','X-Car-Scene':g.scene_id})
                        self.assertTrue(g.status()['navigation']['routes']['cup']['live_ready'])
                        post('/navigate/cup',headers={'X-Car-Navigate':'cup','X-Car-Scene':g.scene_id,
                             'X-Car-Route-Revision':str(g.navigation.revision)})
                        with g.lock:worker=g.worker
                        if worker:worker.join(2)
                        self.assertEqual(len(execute.call_args.args[0]),1)
                        self.assertAlmostEqual(execute.call_args.args[0][0][3],16.5/4.)
                    self.assertEqual(sent,[])
                    self.assertEqual(RuntimeSetup(Path(tmp)/'setup.json').read()['forward_cm_per_sec'],4.)
                finally:
                    server.shutdown();thread.join();g.close()
    def test_measured_rates_and_active_scene_survive_restart(self):
        from runtime_setup import RuntimeSetup
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/'setup.json';store=RuntimeSetup(path)
            self.assertEqual(store.read(),{})
            store.set_active_scene('a'*32)
            saved=store.save_measurements(20,{'forward':4.,'left':30.,'right':24.})
            self.assertAlmostEqual(saved['forward_cm_per_sec'],4.)
            self.assertAlmostEqual(saved['left_deg_per_sec'],100.)
            self.assertAlmostEqual(saved['right_deg_per_sec'],80.)
            self.assertEqual(RuntimeSetup(path).read(),saved)
            self.assertEqual(saved['active_scene_id'],'a'*32)
            changed=store.save_measurements(15,{'forward':2.})
            self.assertIsNone(changed['left_deg_per_sec'])
            self.assertIsNone(changed['right_deg_per_sec'])

    def test_invalid_measurement_never_overwrites_saved_profile(self):
        from runtime_setup import RuntimeSetup
        with TemporaryDirectory() as tmp:
            store=RuntimeSetup(Path(tmp)/'setup.json');original=store.save_measurements(20,{'forward':4.})
            for bad in (0,-1,float('nan'),True):
                with self.assertRaises(ValueError):store.save_measurements(20,{'forward':bad})
                self.assertEqual(store.read(),original)

    def test_offline_save_calibration_makes_straight_route_ready_and_stays_passive(self):
        from runtime_setup import RuntimeSetup
        from voice_gateway import VoiceGateway
        from verification.test_contact_navigation import ContactNavigation
        with TemporaryDirectory() as tmp:
            sent=[];g=VoiceGateway(None,0,0,20,None,post=sent.append)
            g.runtime_setup=RuntimeSetup(Path(tmp)/'setup.json')
            try:
                g.activate_scene(ContactNavigation().contact_scene())
                self.assertFalse(g.navigation.plan('cup')['live_ready'])
                code,_=g.save_calibration({'wheel_level':20,'forward':4.})
                self.assertEqual(code,200)
                route=g.navigation.plan('cup')
                self.assertTrue(route['live_ready'])
                self.assertAlmostEqual(route['timed'][0][3],16.5/4.)
                self.assertEqual(sent,[])
                self.assertEqual(g.status()['calibration']['forward_cm_per_sec'],4.)
            finally:g.close()

    def test_short_test_motion_requires_connection_and_uses_same_motor_protocol(self):
        from voice_gateway import VoiceGateway
        sent=[];g=VoiceGateway(None,0,0,20,None,post=sent.append)
        try:
            g.report_car_connection('offline')
            self.assertEqual(g.test_motion({'action':'forward','wheel_level':20})[0],409)
            g.report_car_connection('online')
            with patch('voice_gateway.execute') as execute:
                self.assertEqual(g.test_motion({'action':'forward','wheel_level':20})[0],202)
                with g.lock:worker=g.worker
                if worker:worker.join(2)
                self.assertEqual(execute.call_args.args[0],[('forward',20,20,1.)])
            self.assertEqual(sent,[])
        finally:g.close()
