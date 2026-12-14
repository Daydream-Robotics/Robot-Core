#!/usr/bin/env python3
"""Web UI for lidar_record and lidar_bench. Standard library only, Python 3.6+ (the Nano's Ubuntu 18.04).

    python3 ui/server.py                      # http://localhost:8765, runs in ~/runs
    python3 ui/server.py --host 0.0.0.0       # on the Nano, open http://<nano-ip>:8765 from the desktop

See README.md, "The UI".
"""

import argparse
import glob
import json
import os
import re
import signal
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))

# subcommands the UI can run, and every flag the page sends. A subcommand ignores the flags it doesn't use
BENCH_COMMANDS = ["which", "health", "range", "bearing", "icp", "converge", "timing", "voxel", "mount", "spin", "cross",
                  "height", "mask", "latency", "replay"]
BENCH_FLAGS = {
    "window-deg", "gate-in", "rmin", "rmax", "psi-deg", "map", "venue", "height", "tau", "every", "sweeps-per-run",
    "max-in", "max-deg", "tol-in", "tol-deg", "offset-in", "offset-deg", "passes", "from", "to", "step", "near-in",
    "margin-deg", "bin-deg", "min-share", "mount-x", "mount-y", "mount-psi-deg", "masks-deg", "masks-deg-1",
    "footprint", "footprint-margin", "ekf-log", "range-ms", "step-ms", "latency-us", "gain", "frame-delay-us", "start", "end",
    "min-in", "min-width-deg", "mount-a", "mount-b", "still-margin-ms", "still-in", "still-deg", "search-in",
    "search-step-in", "search-step-deg", "max-jump-in", "max-jump-deg",
}

# flags that name a file or folder lidar_bench reads. They must be inside the runs folder, the Robot-Core checkout or
# an --allow-dir folder, so the page can't point the bench at any file on the machine
PATH_FLAGS = {"map", "venue", "ekf-log"}
CHECKOUT = os.path.realpath(os.path.join(HERE, "..", "..", ".."))

NAME_RE = re.compile(r"^[A-Za-z0-9_.\-]{1,64}$")
KEY_RE = re.compile(r"^[a-z0-9_]{1,32}$")


class Job:
    """One running lidar_record or lidar_bench process and everything it has printed."""

    def __init__(self, kind, args):
        self.id = uuid.uuid4().hex[:12]
        self.kind = kind
        self.args = args
        self.output = []
        self.code = None
        self.dev = None
        self.started = time.time()
        self.lock = threading.Lock()
        self.proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
                                     bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        # keep every line it prints, then its exit code
        for line in self.proc.stdout:
            with self.lock:
                self.output.append(line)
        self.proc.wait()
        with self.lock:
            self.code = self.proc.returncode

    def stop(self):
        # Ctrl-C, so lidar_record still writes its files
        if self.code is None:
            self.proc.send_signal(signal.SIGINT)

    def state(self):
        with self.lock:
            return {"id": self.id, "kind": self.kind, "running": self.code is None, "code": self.code,
                    "output": "".join(self.output), "seconds": round(time.time() - self.started, 1),
                    "command": " ".join(self.args)}


class App:
    """Paths, the jobs, and what each API call does."""

    def __init__(self, opts):
        self.runs_dir = os.path.abspath(os.path.expanduser(opts.runs))
        self.bench = os.path.abspath(os.path.expanduser(opts.bench))
        self.record = os.path.abspath(os.path.expanduser(opts.record))
        self.jobs = {}
        # request threads add, look up and list jobs at the same time
        self.jobs_lock = threading.Lock()
        os.makedirs(self.runs_dir, exist_ok=True)
        self.allowed_dirs = [os.path.realpath(self.runs_dir), CHECKOUT] + [
            os.path.realpath(os.path.expanduser(d)) for d in (opts.allow_dir or [])]
        # Robot tests ticks, one map per robot ("15", "24"), kept in the runs folder so every browser sees the same
        self.checks_path = os.path.join(self.runs_dir, "robot_checks.json")
        self.checks_lock = threading.Lock()

    def read_checks(self):
        # if there's no ticks file yet nothing is ticked
        if not os.path.isfile(self.checks_path):
            return {}
        with open(self.checks_path) as f:
            return json.load(f)

    def checks(self):
        with self.checks_lock:
            return self.read_checks()

    def set_checks(self, body):
        # body: {"robot": "15", "checks": {"<test or c:CONSTANT id>": true or false, ...}}
        robot = str(body.get("robot", ""))
        if not re.match(r"^[0-9]{1,3}$", robot):
            raise ValueError("bad robot: %r" % (robot,))
        checks = body.get("checks")
        if not isinstance(checks, dict) or not all(isinstance(k, str) and len(k) < 100 and isinstance(v, bool)
                                                   for k, v in checks.items()):
            raise ValueError("checks must map ids to true or false")

        with self.checks_lock:
            data = self.read_checks()
            data.setdefault(robot, {}).update(checks)
            # write a temp file and swap it in so a crash can't leave half a file
            tmp = self.checks_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(data, f, indent=1, sort_keys=True)
            os.replace(tmp, self.checks_path)
            return data[robot]

    def allowed_path(self, key, value):
        # the path as the bench would open it (relative to this server's folder), links followed
        path = os.path.realpath(os.path.expanduser(value))
        if not any(path == d or path.startswith(d + os.sep) for d in self.allowed_dirs):
            raise ValueError("--%s must be inside the runs folder, the checkout or an --allow-dir folder, got %r"
                             % (key, value))
        return path

    def info(self):
        return {"runsDir": self.runs_dir, "bench": os.path.isfile(self.bench), "record": os.path.isfile(self.record),
                "benchPath": self.bench, "recordPath": self.record}

    def ports(self):
        # the by-path names stay with the USB port across reboots, the tty names can swap. by-id can't tell two C1s
        # apart when their adapters share a USB serial, and the driver refuses a tty name without an expected serial
        return (sorted(glob.glob("/dev/serial/by-path/*")) + sorted(glob.glob("/dev/serial/by-id/*")) +
                sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*")))

    def run_path(self, name):
        # if the name isn't a plain folder name in the runs folder refuse it
        if not isinstance(name, str) or not NAME_RE.match(name):
            raise ValueError("bad run name: %r" % (name,))
        return os.path.join(self.runs_dir, name)

    def list_runs(self):
        runs = []
        for name in sorted(os.listdir(self.runs_dir)):
            path = os.path.join(self.runs_dir, name)
            meta_path = os.path.join(path, "meta.txt")
            if not NAME_RE.match(name) or not os.path.isfile(meta_path):
                continue
            meta = {}
            with open(meta_path) as f:
                for line in f:
                    line = line.rstrip("\n")
                    if "=" in line and not line.startswith("#"):
                        key, value = line.split("=", 1)
                        meta[key] = value
            # sweeps from health.csv rows, not counting the header
            sweeps = 0
            health = os.path.join(path, "health.csv")
            if os.path.isfile(health):
                with open(health) as f:
                    sweeps = max(0, sum(1 for _ in f) - 1)
            runs.append({"name": name, "meta": meta, "sweeps": sweeps, "mtime": os.path.getmtime(meta_path)})
        return runs

    def start_bench(self, body):
        cmd = body.get("cmd")
        if cmd not in BENCH_COMMANDS:
            raise ValueError("unknown subcommand %r" % (cmd,))
        if not os.path.isfile(self.bench):
            raise ValueError("lidar_bench isn't built at %s" % self.bench)
        args = [self.bench, cmd]
        for key, value in (body.get("flags") or {}).items():
            value = str(value).strip()
            if value == "":
                continue
            if key not in BENCH_FLAGS or "\n" in value:
                raise ValueError("bad flag %r for %s" % (key, cmd))
            if key in PATH_FLAGS:
                value = self.allowed_path(key, value)
            args += ["--" + key, value]
        runs = body.get("runs") or []
        if not runs:
            raise ValueError("pick at least one run")
        args += [self.run_path(r) for r in runs]
        return self.add_job(Job("bench", args))

    def start_record(self, body):
        if not os.path.isfile(self.record):
            raise ValueError("lidar_record isn't built at %s (build on the Nano with the recorder on)" % self.record)
        dev = body.get("dev", "")
        if not re.match(r"^/dev/(tty[A-Za-z0-9]+|serial/by-(id|path)/[A-Za-z0-9_.:+-]+)$", dev):
            raise ValueError("bad port %r" % (dev,))
        # if this sensor is already recording refuse, the other sensor can record at the same time
        with self.jobs_lock:
            busy = any(j.kind == "record" and j.code is None and j.dev == os.path.realpath(dev)
                       for j in self.jobs.values())
        if busy:
            raise ValueError("this port is already recording")
        # A or B, 0 or 1 from an older page
        sensor = {"A": "A", "B": "B", "0": "A", "1": "B"}.get(str(body.get("sensor", "A")).strip().upper())
        if sensor is None:
            raise ValueError("bad sensor %r" % (body.get("sensor"),))
        serial = str(body.get("expectedSerial", "") or "").strip()
        if serial and not re.match(r"^[0-9A-Fa-f]{32}$", serial):
            raise ValueError("expected serial is the C1's 32 hex digits, got %r" % (serial,))
        out = self.run_path(body.get("name"))
        if os.path.exists(out):
            raise ValueError("%s already exists, pick a new name" % body.get("name"))
        args = [self.record, "--dev", dev, "--sensor", sensor, "--out", out,
                "--seconds", str(float(body.get("seconds", 30)))]
        if serial:
            args += ["--expected-serial", serial]
        if body.get("healthOnly"):
            args.append("--health-only")
        for key, value in (body.get("sets") or {}).items():
            value = str(value).strip()
            if value == "":
                continue
            if not KEY_RE.match(key) or "\n" in value or "=" in key:
                raise ValueError("bad setup key %r" % (key,))
            args += ["--set", "%s=%s" % (key, value)]
        job = Job("record", args)
        job.dev = os.path.realpath(dev)
        return self.add_job(job)

    def add_job(self, job):
        # keep the last 20 jobs
        with self.jobs_lock:
            self.jobs[job.id] = job
            for old in sorted(self.jobs.values(), key=lambda j: j.started)[:-20]:
                if old.code is not None:
                    del self.jobs[old.id]
        return job.state()

    def job(self, job_id):
        with self.jobs_lock:
            return self.jobs.get(job_id)

    def view(self, query):
        if not os.path.isfile(self.bench):
            raise ValueError("lidar_bench isn't built at %s" % self.bench)
        args = [self.bench, "view", "--max-sweeps", str(int(query.get("maxSweeps", ["300"])[0]))]
        psi = query.get("psi", [""])[0]
        if psi:
            args += ["--psi-deg", str(float(psi))]
        # self-filter settings for runs with the sensor on the robot
        masks = query.get("masks", [""])[0].strip()
        if masks:
            if not re.match(r"^[-0-9.:, ]+$", masks):
                raise ValueError("masks are start:end pairs in degrees, comma separated")
            args += ["--masks-deg", masks.replace(" ", "")]
        footprint = query.get("footprint", [""])[0].strip()
        if footprint:
            if not re.match(r"^[-0-9.]+(,[-0-9.]+){3}$", footprint.replace(" ", "")):
                raise ValueError("footprint is front,rear,left,right in inches")
            args += ["--footprint", footprint.replace(" ", "")]
        args.append(self.run_path(query.get("run", [""])[0]))
        proc = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
        out, err = proc.communicate(timeout=120)
        if proc.returncode != 0:
            raise ValueError(err.strip() or "lidar_bench view failed")
        return out


class Handler(BaseHTTPRequestHandler):
    app = None

    def log_message(self, fmt, *args):
        pass

    def send(self, code, body, ctype="application/json"):
        data = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, obj, code=200):
        self.send(code, json.dumps(obj))

    def do_GET(self):
        url = urlparse(self.path)
        query = parse_qs(url.query)
        try:
            if url.path == "/":
                with open(os.path.join(HERE, "index.html"), "rb") as f:
                    self.send(200, f.read(), "text/html; charset=utf-8")
            elif url.path == "/api/info":
                self.send_json(self.app.info())
            elif url.path == "/api/ports":
                self.send_json(self.app.ports())
            elif url.path == "/api/runs":
                self.send_json(self.app.list_runs())
            elif url.path == "/api/job":
                job = self.app.job(query.get("id", [""])[0])
                if not job:
                    self.send_json({"error": "no such job"}, 404)
                else:
                    self.send_json(job.state())
            elif url.path == "/api/view":
                self.send(200, self.app.view(query))
            elif url.path == "/api/checks":
                self.send_json(self.app.checks())
            else:
                self.send_json({"error": "not found"}, 404)
        except Exception as e:  # noqa: BLE001, every error goes back to the page
            self.send_json({"error": str(e)}, 400)

    def do_POST(self):
        url = urlparse(self.path)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if url.path == "/api/bench":
                self.send_json(self.app.start_bench(body))
            elif url.path == "/api/record":
                self.send_json(self.app.start_record(body))
            elif url.path == "/api/checks":
                self.send_json(self.app.set_checks(body))
            elif url.path == "/api/stop":
                job = self.app.job(body.get("id", ""))
                if job:
                    job.stop()
                self.send_json({"ok": bool(job)})
            else:
                self.send_json({"error": "not found"}, 404)
        except Exception as e:  # noqa: BLE001
            self.send_json({"error": str(e)}, 400)


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True


def main():
    build = os.path.join(HERE, "..", "build")
    parser = argparse.ArgumentParser(description="Web UI for lidar_record and lidar_bench")
    parser.add_argument("--runs", default="~/runs", help="folder the runs are recorded to and read from")
    parser.add_argument("--bench", default=os.path.join(build, "lidar_bench"), help="path to lidar_bench")
    parser.add_argument("--record", default=os.path.join(build, "lidar_record"), help="path to lidar_record")
    parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to open it from another computer")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--allow-dir", action="append",
                        help="another folder --map, --venue and --ekf-log may point into, repeat it. The runs folder and "
                             "the checkout always are")
    opts = parser.parse_args()

    Handler.app = App(opts)
    info = Handler.app.info()
    print("runs folder  %s" % info["runsDir"])
    print("lidar_bench  %s%s" % (info["benchPath"], "" if info["bench"] else "  (not built)"))
    print("lidar_record %s%s" % (info["recordPath"], "" if info["record"] else "  (not built, recording is off)"))
    if opts.host != "127.0.0.1":
        print("WARNING: anyone on this network can open the UI and start recordings")
    print("open http://%s:%d" % ("localhost" if opts.host == "127.0.0.1" else opts.host, opts.port))
    try:
        Server((opts.host, opts.port), Handler).serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
