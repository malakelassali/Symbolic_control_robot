"""Local UI validation, isolated computations, cancellation and HTTP routes."""

from html.parser import HTMLParser
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
from time import monotonic, sleep
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen, url2pathname
from urllib.parse import urljoin, urlsplit

from tests import _support
from scripts.robot_ui import ASSETS, JobManager, RobotServer, validate_request
from symbolic_control import RobotZones

REAL_POPEN = subprocess.Popen


def mission():
    return {"zones": RobotZones.default().to_dict(), "initial_state": [.5, 4.5, 0],
            "runs": 2, "seed": 7, "branch": "auto"}


def fake_computation(command, **kwargs):
    """Exercise the real process/pipe lifecycle without a full numerical solve."""
    directory = command[command.index("--output-dir") + 1]
    script = ("import json,sys; from pathlib import Path; p=Path(sys.argv[1]); "
              "print('Computing test controller', flush=True); "
              "(p/'robot-synthesis.json').write_text(json.dumps({'completed_runs':3})); "
              "(p/'robot-trajectories.png').write_bytes(b'\\x89PNG\\r\\n\\x1a\\n'); "
              "(p/'robot-run.json').write_text('{}')")
    return REAL_POPEN([sys.executable, "-u", "-c", script, directory], **kwargs)


def slow_computation(command, **kwargs):
    return REAL_POPEN([sys.executable, "-u", "-c", "import time; print('Working', flush=True); time.sleep(30)"], **kwargs)


def wait_for_job(manager, job_id, timeout=5):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        result = manager.get(job_id)
        if result["status"] not in ("running", "cancelling"):
            return result
        sleep(.01)
    raise AssertionError("The test computation did not finish")


class UIRequestTests(unittest.TestCase):
    def test_normalizes_valid_mission_without_numpy(self):
        normalized = validate_request(mission())
        self.assertEqual(normalized["zones"], mission()["zones"])
        self.assertEqual(normalized["initial_state"], (.5, 4.5, 0))

    def test_rejects_invalid_counts_seed_branches_and_start(self):
        for key, value in (("runs", -1), ("runs", 101), ("runs", 1.5), ("runs", True),
                           ("seed", -1), ("seed", "7"), ("seed", 2**32),
                           ("branch", "R4"), ("initial_state", [4, 4, 0]),
                           ("initial_state", [-1, 2, 0]), ("initial_state", [float("nan"), 2, 0])):
            data = mission(); data[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                validate_request(data)
        with self.assertRaises(ValueError):
            validate_request([])


class UIAssetTests(unittest.TestCase):
    def test_styles_and_script_resolve_beside_directly_opened_html(self):
        class References(HTMLParser):
            assets = []
            def handle_starttag(self, tag, attrs):
                attributes = dict(attrs)
                if tag == "script":
                    self.assets.append(attributes["src"])
                elif tag == "link" and attributes.get("rel") == "stylesheet":
                    self.assets.append(attributes["href"])
        references = References()
        references.feed((ASSETS / "index.html").read_text(encoding="utf-8"))
        self.assertEqual(len(references.assets), 2)
        for asset in references.assets:
            resolved = urlsplit(urljoin((ASSETS / "index.html").as_uri(), asset))
            self.assertTrue(Path(url2pathname(resolved.path)).is_file(), asset)


class UIJobTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.manager = JobManager(Path(self.folder.name))

    def tearDown(self):
        self.manager.close()
        self.folder.cleanup()

    def test_process_completion_and_shared_cache_arguments(self):
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=fake_computation) as spawn:
            job = self.manager.start(mission())
        result = wait_for_job(self.manager, job["id"])
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["summary"]["completed_runs"], 3)
        command = spawn.call_args.args[0]
        self.assertNotIn("--show", command)
        self.assertEqual(command[command.index("--cache-dir") + 1], str(Path(self.folder.name) / "policies"))
        saved = RobotZones.load(self.manager.jobs[job["id"]].directory / "input-zones.json")
        self.assertEqual(saved, RobotZones.default())

    def test_only_one_computation_and_cancel_terminates_process(self):
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=slow_computation):
            job = self.manager.start(mission())
            with self.assertRaisesRegex(RuntimeError, "already running"):
                self.manager.start(mission())
        self.manager.cancel(job["id"])
        self.assertEqual(wait_for_job(self.manager, job["id"])["status"], "cancelled")
        self.assertIsNotNone(self.manager.jobs[job["id"]].process.poll())

    def test_nonzero_exit_is_reported_and_allows_next_run(self):
        def fail(command, **kwargs):
            return REAL_POPEN([sys.executable, "-c", "print('No winning controller for this start'); raise SystemExit(2)"], **kwargs)
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=fail):
            job = self.manager.start(mission())
        result = wait_for_job(self.manager, job["id"])
        self.assertEqual(result["status"], "failed")
        self.assertIn("No winning controller", result["message"])
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=fake_computation):
            second = self.manager.start(mission())
        self.assertEqual(wait_for_job(self.manager, second["id"])["status"], "completed")

    def test_invalid_geometry_does_not_launch_process(self):
        data = mission(); data["zones"].pop("R4")
        with patch("scripts.robot_ui.subprocess.Popen") as spawn, self.assertRaises(ValueError):
            self.manager.start(data)
        spawn.assert_not_called()

    def test_launch_failure_is_recoverable(self):
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=OSError("Cannot launch Python")):
            job = self.manager.start(mission())
        self.assertEqual(job["status"], "failed")
        self.assertIn("Cannot launch Python", job["message"])

    def test_timeout_and_shutdown_stop_workers(self):
        self.manager.timeout = .1
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=slow_computation):
            job = self.manager.start(mission())
        result = wait_for_job(self.manager, job["id"])
        self.assertEqual(result["status"], "cancelled")
        self.assertIn("exceeded", result["message"])
        self.manager.timeout = 30
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=slow_computation):
            second = self.manager.start(mission())
        self.manager.close()
        self.assertIsNotNone(self.manager.jobs[second["id"]].process.poll())


class UIHTTPTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.manager = JobManager(cls.folder.name)
        cls.server = RobotServer(("127.0.0.1", 0), cls.manager)
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown()
        cls.server.server_close()
        cls.thread.join(timeout=3)
        cls.folder.cleanup()

    def fetch(self, path, data=None, headers=None):
        request = Request(self.server.origin + path,
                          data=json.dumps(data).encode() if data is not None else None,
                          headers=headers or {})
        return urlopen(request, timeout=5)

    def test_assets_and_default_config(self):
        with self.fetch("/") as response:
            self.assertIn(b"Robot mission lab", response.read())
            self.assertIn("frame-ancestors 'none'", response.headers["Content-Security-Policy"])
        with self.fetch("/api/config") as response:
            config = json.load(response)
        self.assertEqual(config["zones"], mission()["zones"])
        self.assertEqual(config["token"], self.server.token)

    def test_index_alias_and_browser_assets_are_served(self):
        with self.fetch("/index.html") as response:
            self.assertIn(b"Start the local robot app", response.read())
        for path, content_type in (("/style.css", "text/css"), ("/app.js", "text/javascript")):
            with self.subTest(path=path), self.fetch(path) as response:
                self.assertIn(content_type, response.headers["Content-Type"])
                self.assertGreater(len(response.read()), 100)

    def test_denies_missing_token_foreign_origin_and_host(self):
        for headers in ({}, {"X-Robot-Token": self.server.token, "Origin": "https://example.com"},
                        {"X-Robot-Token": self.server.token, "Host": "example.com"}):
            with self.subTest(headers=headers), self.assertRaises(HTTPError) as error:
                self.fetch("/api/jobs", mission(), headers)
            self.assertEqual(error.exception.code, 403)

    def test_unknown_routes_do_not_expose_workspace_files(self):
        for path in ("/README.md", "/../README.md", "/api/jobs/nonexistent", "/api/jobs/x/../../README.md"):
            with self.subTest(path=path), self.assertRaises(HTTPError) as error:
                self.fetch(path)
            self.assertEqual(error.exception.code, 404)

    def test_job_endpoint_and_downloads(self):
        headers = {"Content-Type": "application/json", "X-Robot-Token": self.server.token}
        with patch("scripts.robot_ui.subprocess.Popen", side_effect=fake_computation):
            with self.fetch("/api/jobs", mission(), headers) as response:
                self.assertEqual(response.status, 202)
                job = json.load(response)
        wait_for_job(self.manager, job["id"])
        with self.fetch(f"/api/jobs/{job['id']}") as response:
            self.assertEqual(json.load(response)["status"], "completed")
        with self.fetch(f"/api/jobs/{job['id']}/plot") as response:
            self.assertEqual(response.headers["Content-Type"], "image/png")
            self.assertTrue(response.read().startswith(b"\x89PNG"))
        with self.fetch(f"/api/jobs/{job['id']}/data") as response:
            self.assertIn("attachment", response.headers["Content-Disposition"])

    def test_malformed_input_is_rejected(self):
        headers = {"Content-Type": "application/json", "X-Robot-Token": self.server.token}
        data = mission(); data["runs"] = 1000000
        with self.assertRaises(HTTPError) as error:
            self.fetch("/api/jobs", data, headers)
        self.assertEqual(error.exception.code, 400)


if __name__ == "__main__":
    unittest.main()
