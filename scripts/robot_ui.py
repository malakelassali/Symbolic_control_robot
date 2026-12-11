"""Local browser interface for the real robot controller. No web dependencies.

Run: python scripts/robot_ui.py
"""

import argparse
from collections import deque
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import os
import subprocess
import sys
import threading
from time import monotonic
from urllib.parse import urlsplit
import uuid
import webbrowser

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from examples.transition_examples import make_robot
from symbolic_control import RobotZones

ASSETS = Path(__file__).with_name("robot_ui_assets")


def validate_request(data):
    if not isinstance(data, dict):
        raise ValueError("Expected a mission object")
    zones = RobotZones.from_dict(data.get("zones"))
    _, grid, _ = make_robot("paper")
    zones.validate_grid(grid)
    branch = data.get("branch", "auto")
    initial = zones.validate_initial_state(grid, data.get("initial_state", (.5, 4.5, 0)), branch)
    runs, seed = data.get("runs", 50), data.get("seed", 7)
    if type(runs) is not int or not 0 <= runs <= 100:
        raise ValueError("Disturbed runs must be a whole number from 0 to 100")
    if type(seed) is not int or not 0 <= seed <= 2**32-1:
        raise ValueError("Seed must be a whole number from 0 to 4294967295")
    return {"zones": zones.to_dict(), "initial_state": initial,
            "branch": branch, "runs": runs, "seed": seed}


@dataclass
class Job:
    id: str
    directory: Path
    request: dict
    status: str = "running"
    message: str = "Preparing the controller. A new layout usually takes about a minute."
    started: float = field(default_factory=monotonic)
    finished: float | None = None
    logs: deque = field(default_factory=lambda: deque(maxlen=150))
    process: subprocess.Popen | None = None
    summary: dict | None = None

    def snapshot(self):
        return {"id": self.id, "status": self.status, "message": self.message,
                "elapsed_seconds": round((self.finished or monotonic()) - self.started, 1),
                "logs": list(self.logs), "summary": self.summary,
                "request": self.request}


class JobManager:
    """One isolated computation at a time; HTTP and the form stay responsive."""

    def __init__(self, output_dir, *, timeout=900):
        self.output_dir = Path(output_dir)
        self.timeout = timeout
        self.jobs = {}
        self.lock = threading.RLock()

    def start(self, data):
        request = validate_request(data)
        with self.lock:
            if any(job.status in ("running", "cancelling") for job in self.jobs.values()):
                raise RuntimeError("A computation is already running. Wait for it or cancel it first.")
            # Keep HTTP state bounded. Completed artifacts remain on disk.
            while len(self.jobs) >= 20:
                del self.jobs[next(iter(self.jobs))]
            job_id = uuid.uuid4().hex
            directory = self.output_dir / "jobs" / job_id
            directory.mkdir(parents=True, exist_ok=False)
            (directory / "input-zones.json").write_text(json.dumps(request["zones"]), encoding="utf-8")
            job = Job(job_id, directory, request)
            self.jobs[job_id] = job
            command = [sys.executable, "-u", str(ROOT / "scripts/run_robot.py"),
                       "--zones", str(directory / "input-zones.json"),
                       "--initial", *map(str, request["initial_state"]),
                       "--branch", request["branch"], "--runs", str(request["runs"]),
                       "--seed", str(request["seed"]), "--output-dir", str(directory),
                       "--cache-dir", str(self.output_dir / "policies")]
            try:
                environment = os.environ.copy()
                environment["PYTHONIOENCODING"] = "utf-8"
                job.process = subprocess.Popen(command, cwd=ROOT, stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                    env=environment,
                    creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            except OSError as exc:
                job.status, job.message, job.finished = "failed", str(exc), monotonic()
                return job.snapshot()
            threading.Thread(target=self._watch, args=(job,), daemon=True).start()
            return job.snapshot()

    def _watch(self, job):
        timer = threading.Timer(self.timeout, self.cancel, args=(job.id, "Computation exceeded 15 minutes. Try another layout."))
        timer.daemon = True
        timer.start()
        try:
            for line in job.process.stdout:
                line = line.strip()[:2000]
                if line:
                    with self.lock:
                        job.logs.append(line)
                        if job.status == "running":
                            job.message = line
            code = job.process.wait()
            with self.lock:
                if job.status == "cancelling":
                    job.status = "cancelled"
                elif code != 0:
                    job.status = "failed"
                    job.message = (job.logs[-1] if job.logs else "The computation could not finish.")
                else:
                    try:
                        job.summary = json.loads((job.directory / "robot-synthesis.json").read_text(encoding="utf-8"))
                        if not (job.directory / "robot-trajectories.png").is_file():
                            raise ValueError("The trajectory plot was not created")
                        job.status, job.message = "completed", "Computation complete. All requested runs finished."
                    except (OSError, ValueError) as exc:
                        job.status, job.message = "failed", f"Could not read the result: {exc}"
                job.finished = monotonic()
        finally:
            timer.cancel()
            job.process.stdout.close()

    def get(self, job_id):
        with self.lock:
            return self.jobs[job_id].snapshot()

    def read_artifact(self, job_id, filename):
        with self.lock:
            job = self.jobs[job_id]
            if job.status != "completed":
                raise KeyError(job_id)
            return (job.directory / filename).read_bytes()

    def cancel(self, job_id, message="Computation cancelled. You can edit the zones and try again."):
        with self.lock:
            job = self.jobs[job_id]
            if job.status == "running":
                job.status, job.message = "cancelling", message
                if job.process.poll() is None:
                    job.process.terminate()
            return job.snapshot()

    def close(self):
        with self.lock:
            processes = [job.process for job in self.jobs.values()
                         if job.process is not None and job.process.poll() is None]
            for job in self.jobs.values():
                if job.status == "running":
                    self.cancel(job.id)
        for process in processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


class RobotServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, address, manager):
        super().__init__(address, RobotHandler)
        self.manager = manager
        self.token = secrets.token_urlsafe(32)

    @property
    def origin(self):
        return f"http://127.0.0.1:{self.server_port}"

    def server_close(self):
        self.manager.close()
        super().server_close()


class RobotHandler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def _send(self, status, data, content_type="application/json; charset=utf-8", filename=None):
        if isinstance(data, (dict, list)):
            data = json.dumps(data, allow_nan=False).encode("utf-8")
        elif isinstance(data, str):
            data = data.encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob: data:; style-src 'self'; script-src 'self'; connect-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        if filename:
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _local_request(self):
        # Pin the host and origin; no LAN exposure or cross-site job creation.
        if self.headers.get("Host") != f"127.0.0.1:{self.server.server_port}":
            self._send(403, {"error": "Use the local URL printed by the server"})
            return False
        origin = self.headers.get("Origin")
        if origin and origin != self.server.origin:
            self._send(403, {"error": "Only this local interface can make requests"})
            return False
        return True

    def do_GET(self):
        if not self._local_request():
            return
        path = urlsplit(self.path).path
        assets = {"/": ("index.html", "text/html; charset=utf-8"),
                  "/index.html": ("index.html", "text/html; charset=utf-8"),
                  "/app.js": ("app.js", "text/javascript; charset=utf-8"),
                  "/style.css": ("style.css", "text/css; charset=utf-8")}
        if path in assets:
            name, kind = assets[path]
            return self._send(200, (ASSETS / name).read_bytes(), kind)
        if path == "/api/config":
            return self._send(200, {"token": self.server.token, "zones": RobotZones.default().to_dict(),
                                    "initial_state": [.5, 4.5, 0]})
        parts = path.strip("/").split("/")
        if len(parts) in (3, 4) and parts[:2] == ["api", "jobs"]:
            job_id = parts[2]
            try:
                job = self.server.manager.get(job_id)
            except KeyError:
                return self._send(404, {"error": "Computation not found; start a new run"})
            if len(parts) == 3:
                return self._send(200, job)
            files = {"plot": ("robot-trajectories.png", "image/png"),
                     "data": ("robot-run.json", "application/json"),
                     "zones": ("input-zones.json", "application/json")}
            if job["status"] == "completed" and parts[3] in files:
                name, kind = files[parts[3]]
                try:
                    data = self.server.manager.read_artifact(job_id, name)
                except (KeyError, OSError):
                    return self._send(404, {"error": "Result is no longer available; compute it again"})
                return self._send(200, data, kind, filename=name if parts[3] != "plot" else None)
        self._send(404, {"error": "Not found"})

    def do_POST(self):
        if not self._local_request():
            return
        if not secrets.compare_digest(self.headers.get("X-Robot-Token", ""), self.server.token):
            return self._send(403, {"error": "Reload the interface before computing"})
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self._send(415, {"error": "Expected JSON input"})
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 16384:
                return self._send(413, {"error": "Request is too large or empty"})
            data = json.loads(self.rfile.read(length))
            path = urlsplit(self.path).path
            if path == "/api/jobs":
                return self._send(202, self.server.manager.start(data))
            parts = path.strip("/").split("/")
            if len(parts) == 4 and parts[:2] == ["api", "jobs"] and parts[3] == "cancel":
                return self._send(200, self.server.manager.cancel(parts[2]))
            self._send(404, {"error": "Not found"})
        except (ValueError, TypeError) as exc:
            self._send(400, {"error": str(exc)})
        except KeyError:
            self._send(404, {"error": "Computation not found"})
        except RuntimeError as exc:
            self._send(409, {"error": str(exc)})
        except OSError as exc:
            self._send(500, {"error": f"Could not start computation: {exc}"})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=ROOT / "reports" / "ui")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("Port must be between 0 and 65535")
    try:
        import numpy
        import matplotlib
    except ImportError:
        parser.error('Install simulation dependencies first: python -m pip install -e ".[simulation]"')
    try:
        server = RobotServer(("127.0.0.1", args.port), JobManager(args.output_dir.resolve()))
    except OSError as exc:
        parser.error(f"Cannot open local interface: {exc}. Try --port 8766")
    print(f"Robot interface: {server.origin}", flush=True)
    print("Keep this terminal open. Press Ctrl+C to stop.", flush=True)
    if not args.no_browser:
        webbrowser.open(server.origin)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
