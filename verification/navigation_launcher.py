"""Launcher lifecycle checks; never drive the car or open a browser."""
import importlib.util
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch, MagicMock


class Launcher(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        filename = Path(__file__).resolve().parents[1] / "tools/navigation_launcher.py"
        assert filename.is_file(), "The desktop launcher has not been implemented"
        spec = importlib.util.spec_from_file_location("navigation_launcher", filename)
        cls.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.module)

    def test_existing_backend_is_reused_without_spawning(self):
        with TemporaryDirectory() as folder, patch.object(self.module, "probe_backend", return_value=True), \
                patch.object(self.module.subprocess, "Popen") as spawn:
            result = self.module.ensure_backend(["python", "gateway.py"], "http://127.0.0.1:8876", Path(folder))
        self.assertIsNone(result)
        spawn.assert_not_called()

    def test_unrelated_port_owner_is_not_replaced(self):
        with TemporaryDirectory() as folder, \
                patch.object(self.module, "probe_backend", side_effect=RuntimeError("another service")), \
                patch.object(self.module.subprocess, "Popen") as spawn:
            with self.assertRaisesRegex(RuntimeError, "another service"):
                self.module.ensure_backend(["python"], "http://127.0.0.1:8876", Path(folder))
        spawn.assert_not_called()

    def test_new_backend_is_polled_until_ready(self):
        process = MagicMock(pid=1234)
        process.poll.return_value = None
        with TemporaryDirectory() as folder, \
                patch.object(self.module, "probe_backend", side_effect=[False, False, True]), \
                patch.object(self.module.subprocess, "Popen", return_value=process) as spawn, \
                patch.object(self.module.time, "sleep"):
            result = self.module.ensure_backend(["python", "gateway.py"], "http://127.0.0.1:8876", Path(folder))
        self.assertIs(result, process)
        self.assertEqual(spawn.call_count, 1)

    def test_default_command_uses_live_mode_without_connecting_car(self):
        root = Path(__file__).resolve().parents[1]
        command = self.module.backend_command(root, Path(sys.executable), 8876)
        self.assertEqual(command[0], sys.executable)
        self.assertEqual(command[command.index("--port") + 1], "8876")
        self.assertIn("--live", command)
        self.assertIn("--watch-car", command)
        self.assertNotIn("--poll-car", command)
        self.assertNotIn("--car-serial-port", command)
        self.assertNotIn("--navigation-gs", command)  # no uncalibrated legacy route at boot
        self.assertTrue(Path(command[command.index("--scene") + 1]).is_file())

    def test_closed_port_connection_timeout_counts_as_offline(self):
        # Some local Windows firewall setups drop SYN packets to closed ports.
        with patch("socket.create_connection", side_effect=TimeoutError("timed out")):
            self.assertFalse(self.module.probe_backend("http://127.0.0.1:8876"))

    def test_connected_but_unresponsive_server_is_not_treated_as_offline(self):
        from urllib.error import URLError
        with patch("socket.create_connection", return_value=MagicMock()), \
                patch.object(self.module.OPENER, "open", side_effect=URLError(TimeoutError("HTTP timeout"))):
            with self.assertRaises(RuntimeError):
                self.module.probe_backend("http://127.0.0.1:8876")


if __name__ == "__main__":
    unittest.main()
