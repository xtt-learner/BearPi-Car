"""Connection monitoring never reads the task mailbox or drives motors."""
import sys
import unittest
from pathlib import Path
from threading import Event
from unittest.mock import patch,MagicMock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import voice_gateway


class CarConnection(unittest.TestCase):
    def test_reconnect_changes_status_without_dispatching_commands(self):
        stop=Event();states=[];gateway=MagicMock()
        def report(state):
            states.append(state)
            if state=='online':stop.set()
        gateway.report_car_connection.side_effect=report
        response=MagicMock();response.__enter__.return_value=response
        response.status=200;response.read.return_value=b'{"version":"v13","queue":1}'
        opener=MagicMock();opener.open.side_effect=[TimeoutError('offline'),response]
        with patch.object(voice_gateway,'build_opener',return_value=opener):
            voice_gateway.read_car_status('http://192.168.4.1/voice/status',gateway,stop,interval=.001)
        self.assertEqual(states,['offline','online'])
        gateway.submit.assert_not_called()
        for call in opener.open.call_args_list:
            request=call.args[0]
            self.assertEqual(request.full_url,'http://192.168.4.1/voice/status')
            self.assertEqual(request.get_method(),'GET')

    def test_old_firmware_root_fallback_is_read_only(self):
        from urllib.error import HTTPError
        stop=Event();gateway=MagicMock();gateway.report_car_connection.side_effect=lambda state:stop.set()
        response=MagicMock();response.__enter__.return_value=response
        response.status=200;response.read.return_value=b'<!doctype html><title>BearPi car</title>'
        opener=MagicMock();opener.open.side_effect=[HTTPError('x',404,'missing',{},None),response]
        with patch.object(voice_gateway,'build_opener',return_value=opener):
            voice_gateway.read_car_status('http://192.168.4.1/voice/status',gateway,stop)
        self.assertEqual([call.args[0].full_url for call in opener.open.call_args_list],
                         ['http://192.168.4.1/voice/status','http://192.168.4.1/'])
        gateway.submit.assert_not_called()
        gateway.report_car_connection.assert_called_once_with('online')
