"""Unit tests for the voice map and the gateway's intent layer."""

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

from voice_gateway import VoiceGateway  # noqa: E402
from voice_map import VoiceMap, VoiceMapError  # noqa: E402


class FakeNavigation:
    def __init__(self, seconds=0.05):
        self.targets = {"t": {}}
        self.source = "start"
        self.revision = 0
        self.calls = []
        self.seconds = seconds

    def plan(self, target_id):
        return {
            "preview": [("forward", 20, 20, 10.0)],
            "timed": [("forward", 20, 20, self.seconds)],
            "geometry": {}, "gs_geometry": {},
        }

    def plan_home(self):
        return {
            "preview": [("forward", 20, 20, 10.0)],
            "timed": [("forward", 20, 20, self.seconds)],
            "geometry": {}, "gs_geometry": {}, "home": True,
        }

    def finish(self, target_id, segment):
        self.calls.append(("finish", target_id))
        self.source = target_id

    def finish_home(self):
        self.calls.append(("home",))
        self.source = "start"

    def edit_pose(self, source, pose=None):
        self.calls.append(("edit", source))
        self.source = source

    def status(self):
        return {}


def make_gateway(map_path=None, navigation=None, post=None, turn_rate=None, voice_map=None):
    if voice_map is None:
        voice_map = VoiceMap(map_path or (ROOT / "tools" / "voice_map.json"))
    return VoiceGateway(None, 0.0, 0.0, 20, None, post, 0.5, {}, navigation,
                        voice_map=voice_map, turn_rate=turn_rate)


class VoiceMapTests(unittest.TestCase):
    def test_default_map_resolves_actions(self):
        voice_map = VoiceMap(ROOT / "tools" / "voice_map.json")
        self.assertEqual(voice_map.resolve(22)["do"], "forward")
        self.assertEqual(voice_map.resolve(5)["deg"], 30.0)
        self.assertEqual(voice_map.resolve(9)["do"], "home")
        self.assertEqual(len(voice_map.resolve(10)["steps"]), 3)

    def test_rejects_unknown_action(self):
        path = ROOT / "verification" / "_bad_map.json"
        path.write_text(json.dumps({"version": 1, "commands": {"5": {"do": "fly"}}}), encoding="utf-8")
        try:
            with self.assertRaises(VoiceMapError):
                VoiceMap(path)
        finally:
            path.unlink()

    def test_rejects_nested_macro(self):
        path = ROOT / "verification" / "_bad_macro.json"
        path.write_text(json.dumps({
            "version": 1,
            "commands": {"5": {"do": "macro", "steps": [
                {"do": "macro", "steps": [{"do": "forward"}]}]}},
        }), encoding="utf-8")
        try:
            with self.assertRaises(VoiceMapError):
                VoiceMap(path)
        finally:
            path.unlink()


class GatewayTests(unittest.TestCase):
    def test_forward_and_stop(self):
        gateway = make_gateway()
        try:
            status, _ = gateway.submit(22)
            self.assertEqual(status, 202)
            self.assertTrue(gateway.worker is not None or gateway.state == "previewed")
            gateway.worker.join(2)
            status, _ = gateway.submit(24)
            self.assertEqual(status, 202)
            if gateway.worker is not None:
                gateway.worker.join(2)
            self.assertEqual(gateway.state, "stopped")
        finally:
            gateway.close()

    def test_stop_is_accepted_without_map_entry(self):
        gateway = make_gateway(voice_map=VoiceMap())
        try:
            status, _ = gateway.submit(24)
            self.assertEqual(status, 202)
            if gateway.worker is not None:
                gateway.worker.join(2)
            self.assertEqual(gateway.state, "stopped")
        finally:
            gateway.close()

    def test_unknown_id_returns_422(self):
        gateway = make_gateway()
        try:
            status, payload = gateway.submit(99)
            self.assertEqual(status, 422)
            self.assertEqual(payload["id"], 99)
        finally:
            gateway.close()

    def test_turn_requires_calibration(self):
        gateway = make_gateway()
        try:
            status, payload = gateway.submit(5)
            self.assertEqual(status, 409)
            self.assertIn("标定", payload["error"])
        finally:
            gateway.close()

    def test_turn_with_calibration_previews(self):
        gateway = make_gateway(turn_rate=90)
        try:
            status, _ = gateway.submit(5)
            self.assertEqual(status, 202)
            gateway.worker.join(2)
            self.assertEqual(gateway.steps[0][3], 1.0 / 3.0)
        finally:
            gateway.close()

    def test_fast_and_level_are_instant(self):
        gateway = make_gateway()
        try:
            status, payload = gateway.submit(11)
            self.assertEqual((status, payload["fast"]), (200, True))
            status, payload = gateway.submit(12)
            self.assertEqual((status, payload["level"]), (200, 25))
        finally:
            gateway.close()

    def test_local_intent_is_delegated(self):
        path = ROOT / "verification" / "_local_map.json"
        path.write_text(json.dumps({
            "version": 1,
            "commands": {"22": {"do": "forward", "local": True}},
        }), encoding="utf-8")
        try:
            gateway = make_gateway(path)
            status, payload = gateway.submit(22)
            self.assertEqual(status, 202)
            self.assertTrue(payload.get("delegated"))
            self.assertEqual(gateway.state, "delegated")
            self.assertIsNone(gateway.worker)
        finally:
            gateway.close()
            path.unlink()

    def test_stop_during_motion_marks_pose_unknown(self):
        navigation = FakeNavigation(seconds=0.5)
        gateway = make_gateway(navigation=navigation, post=lambda body: {"session": "1"})
        try:
            status, _ = gateway.navigate("t", revision="0")
            self.assertEqual(status, 202)
            gateway.worker.join(2)
            self.assertIn(("finish", "t"), navigation.calls)
            status, _ = gateway.navigate("t", revision="0")
            self.assertEqual(status, 202)
            status, _ = gateway.submit(24)
            self.assertEqual(status, 202)
            gateway.worker.join(2)
            self.assertIn(("edit", "unknown"), navigation.calls)
        finally:
            gateway.close()

    def test_home_route_uses_plan_home(self):
        navigation = FakeNavigation(seconds=0.05)
        navigation.source = "t"
        gateway = make_gateway(navigation=navigation, post=lambda body: {"session": "1"})
        try:
            status, _ = gateway.submit(9)
            self.assertEqual(status, 202)
            gateway.worker.join(2)
            self.assertIn(("home",), navigation.calls)
        finally:
            gateway.close()


if __name__ == "__main__":
    unittest.main()
