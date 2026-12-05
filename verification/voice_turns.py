"""Voice turn regressions using a fake car; never connect to board hardware."""

from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
from types import SimpleNamespace
import unittest
from urllib.request import ProxyHandler, Request, build_opener

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from voice_gateway import VoiceGateway, handler_for
from voice_map import VoiceMap


class VoiceTurnsTest(unittest.TestCase):
    def gateway(self, **options):
        values = dict(left_id=5, right_id=6, turn_level=15, turn_seconds=0.02)
        values.update(options)
        gateway = VoiceGateway(None, 0, 0, 20, None, **values)
        self.addCleanup(gateway.close)
        return gateway

    def finish(self, gateway):
        with gateway.lock:
            worker = gateway.worker
        if worker is not None:
            worker.join(2)
            self.assertFalse(worker.is_alive(), "Movement must finish or cancel promptly")

    def test_unconfigured_learned_words_do_not_move(self):
        gateway = VoiceGateway(None, 0, 0, 20, None, voice_map=VoiceMap())
        self.addCleanup(gateway.close)
        for command_id in (5, 6, 25, 28):
            self.assertEqual(gateway.submit(command_id)[0], 422)
        self.assertEqual(gateway.status()["state"], "idle")

    def test_http_turns_drive_opposite_wheels_and_stop(self):
        sent = []

        def post(command):
            sent.append(command)
            return {"session": "17"} if command == "arm" else {}

        gateway = self.gateway(post=post)
        opener = build_opener(ProxyHandler({}))
        with ThreadingHTTPServer(("127.0.0.1", 0), handler_for(gateway)) as server:
            thread = Thread(target=server.serve_forever)
            thread.start()
            try:
                for command_id, wheels in ((5, (-15, 15)), (6, (15, -15)), (5, (-15, 15))):
                    with self.subTest(command_id=command_id, wheels=wheels):
                        sent.clear()
                        request = Request(
                            f"http://127.0.0.1:{server.server_port}/voice/command",
                            data=json.dumps({"command_id": command_id}).encode("ascii"),
                            headers={"Content-Type": "application/json"},
                        )
                        with opener.open(request, timeout=2) as response:
                            self.assertEqual(response.status, 202)
                        self.finish(gateway)
                        self.assertEqual(sent[0], "arm")
                        self.assertEqual(sent[-1], "stop")
                        frames = [line.split() for line in sent if line.startswith("drive ")]
                        self.assertTrue(frames)
                        self.assertTrue(all(tuple(map(int, frame[3:])) == wheels for frame in frames))
                        self.assertEqual(gateway.status()["state"], "completed")
            finally:
                server.shutdown()
                thread.join()

    def test_turn_settings_are_independent_of_forward_settings(self):
        gateway = self.gateway(turn_level=12, turn_seconds=0.4, manual_seconds=0.7)
        commands = {row["command_id"]: row for row in gateway.status()["manual_commands"]}
        self.assertEqual((commands[5]["left"], commands[5]["right"], commands[5]["seconds"]), (-12, 12, 0.4))
        self.assertEqual((commands[6]["left"], commands[6]["right"], commands[6]["seconds"]), (12, -12, 0.4))
        self.assertEqual((commands[22]["left"], commands[22]["right"], commands[22]["seconds"]), (20, 20, 0.7))
        self.assertEqual((commands[23]["left"], commands[23]["right"]), (-20, -20))

    def test_stop_interrupts_turn_and_busy_turn_is_rejected(self):
        driving = Event()
        sent = []

        def post(command):
            sent.append(command)
            if command.startswith("drive "):
                driving.set()
            return {"session": "2"} if command == "arm" else {}

        gateway = self.gateway(post=post, turn_seconds=10)
        self.assertEqual(gateway.submit(5)[0], 202)
        self.assertTrue(driving.wait(2))
        self.assertEqual(gateway.submit(6)[0], 409)
        self.assertEqual(gateway.submit(24)[0], 202)
        self.finish(gateway)
        self.assertEqual(gateway.status()["state"], "stopped")
        self.assertEqual(sent[-1], "stop")
        self.assertNotIn("15 -15", "\n".join(sent))

    def test_occupied_session_never_sends_motion_or_stops_other_driver(self):
        sent = []

        def post(command):
            sent.append(command)
            raise OSError("control busy")

        gateway = self.gateway(post=post)
        self.assertEqual(gateway.submit(5)[0], 202)
        self.finish(gateway)
        self.assertEqual(sent, ["arm"])
        self.assertEqual(gateway.status()["state"], "error")

    def test_drive_failure_stops_and_invalidates_estimated_navigation_pose(self):
        sent, poses = [], []

        def post(command):
            sent.append(command)
            if command.startswith("drive "):
                raise OSError("connection lost")
            return {"session": "3"} if command == "arm" else {}

        navigation = SimpleNamespace(targets={}, edit_pose=poses.append, status=lambda: {})
        gateway = self.gateway(post=post, navigation=navigation)
        gateway.submit(6)
        self.finish(gateway)
        self.assertEqual(sent[-1], "stop")
        self.assertEqual(poses, ["unknown"])
        self.assertEqual(gateway.status()["state"], "error")

    def test_preview_never_opens_a_car_session(self):
        gateway = self.gateway()
        self.assertEqual(gateway.submit(6)[0], 202)
        self.finish(gateway)
        self.assertEqual(gateway.status()["mode"], "preview")
        self.assertEqual(gateway.status()["state"], "previewed")

    def test_invalid_turn_config_is_rejected_before_starting_server(self):
        cases = (
            ("--left-id", "22"), ("--right-id", "0"), ("--left-id", "256"),
            ("--left-id", "5", "--right-id", "5"),
            ("--left-id", "5", "--blue-cup-id", "5", "--scene", str(ROOT / "dashboard/demo/scene.json")),
            ("--voice-turn-level", "0"), ("--voice-turn-level", "31"),
            ("--voice-turn-seconds", "0"), ("--voice-turn-seconds", "nan"),
        )
        for options in cases:
            with self.subTest(options=options):
                result = subprocess.run(
                    [sys.executable, str(ROOT / "tools/voice_gateway.py"), *options],
                    capture_output=True, timeout=5,
                )
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertNotIn(b"unrecognized arguments", result.stderr)


if __name__ == "__main__":
    unittest.main()
