"""Receives scans from the headset, builds the models and sends them back.

Run it in the rmscan environment and leave it open: python receive.py
"""

import argparse
import hmac
import json
import queue
import re
import shlex
import shutil
import socket
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from headset_model import ModelError, convert

DISCOVERY_PORT = 47810
HTTP_PORT = 47811
DISCOVERY_QUESTION = b"RMSCAN1?"
SCAN_ID = re.compile(r"\d{8}T\d{6}Z(-\d{1,3})?")
SCAN_FILE = re.compile(r"session\.json|frames\.jsonl|images/(left|right)/\d{6}\.jpg")
KEY = re.compile(r"[0-9a-f]{32}")
CODE = re.compile(r"\d{4}")
MAX_FILE = 50_000_000
# What scan.py prints, and the short text (up to 28 characters) for the headset.
STAGES = {
    "Comparing": "PLACING PHOTOS",
    "Measuring depth": "MEASURING DEPTH",
    "Building the surface": "BUILDING SURFACE",
    "Sharpening the surface": "SHARPENING SURFACE",
    "Adding the texture": "ADDING TEXTURE",
}


class Headsets:
    """The headsets that were allowed to connect, and the one that is asking."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.allowed = json.loads(path.read_text()) if path.exists() else []
        self.refused = set()
        self.waiting = None
        self.questions = queue.Queue()

    def check(self, key, code):
        """Returns True if allowed. Otherwise asks the person, one headset at a time."""
        with self.lock:
            if any(hmac.compare_digest(key, known) for known in self.allowed):
                return True
            if self.waiting is None and (key, code) not in self.refused:
                self.waiting = (key, code)
                self.questions.put(self.waiting)
            return False

    def answer(self, question, yes):
        with self.lock:
            self.waiting = None
            if yes:
                self.allowed.append(question[0])
                self.path.write_text(json.dumps(self.allowed))
            else:
                self.refused.add(question)


class Scans:
    """Received scans on disk, and the thread that builds them one at a time.

    folder/scans/ID holds the photos, folder/models/ID the result. The files
    "complete" and "failed" record the state, so a restart picks up where it was.
    """

    def __init__(self, folder, scan_script, scan_arguments):
        self.folder = folder
        self.scan_script = scan_script
        self.scan_arguments = scan_arguments
        self.lock = threading.Lock()
        self.stages = {}  # scans waiting or being built
        self.jobs = queue.Queue()
        self.process = None
        for marker in sorted((folder / "scans").glob("*/complete")):
            if self.state(marker.parent.name)[0] == "received":
                self.enqueue(marker.parent.name)

    def photos(self, scan):
        return self.folder / "scans" / scan

    def results(self, scan):
        return self.folder / "models" / scan

    def state(self, scan):
        """Returns (state, text for the headset)."""
        with self.lock:
            if scan in self.stages:
                return "building", self.stages[scan]
        if (self.results(scan) / "model.rmm").exists():
            return "done", ""
        if (self.results(scan) / "failed").exists():
            return "failed", ""
        if (self.photos(scan) / "complete").exists():
            return "received", ""
        return "missing", ""

    def files(self, scan):
        root = self.photos(scan)
        for path in sorted(root.rglob("*")):
            name = path.relative_to(root).as_posix()
            if SCAN_FILE.fullmatch(name):
                yield name, path.stat().st_size

    def store(self, scan, name, stream, size):
        target = self.photos(scan) / name
        target.parent.mkdir(parents=True, exist_ok=True)
        partial = target.with_name(target.name + ".partial")
        with open(partial, "wb") as out:
            while size > 0:
                block = stream.read(min(size, 1 << 20))
                if not block:
                    raise ConnectionError("The headset stopped sending.")
                out.write(block)
                size -= len(block)
        partial.replace(target)

    def finish(self, scan, count):
        """All files were sent. Returns False if some are not here."""
        if len(list(self.files(scan))) != count or count == 0:
            return False
        if self.state(scan)[0] == "missing":
            (self.photos(scan) / "complete").touch()
            print(f"\nReceived scan {scan} ({count} files).", flush=True)
            self.enqueue(scan)
        return True

    def enqueue(self, scan):
        with self.lock:
            if scan in self.stages:
                return
            self.stages[scan] = "WAITING ON COMPUTER"
        self.jobs.put(scan)

    def rebuild(self, scan):
        results = self.results(scan)
        for name in ("failed", "model.rmm"):
            (results / name).unlink(missing_ok=True)
        self.enqueue(scan)

    def run(self):
        while True:
            scan = self.jobs.get()
            results = self.results(scan)
            results.mkdir(parents=True, exist_ok=True)
            try:
                self.build(scan, results)
                print(f"Model of scan {scan} is ready: {results / 'model.glb'}", flush=True)
            except (ModelError, OSError) as problem:
                print(f"Scan {scan} failed: {problem}\nTo try again: python receive.py --rebuild {scan}",
                      file=sys.stderr, flush=True)
                (results / "failed").touch()
            with self.lock:
                del self.stages[scan]

    def build(self, scan, results):
        print(f"Building the model of scan {scan}.", flush=True)
        command = [sys.executable, "-u", str(self.scan_script), str(self.photos(scan)), str(results), *self.scan_arguments]
        # stderr is shown with the rest, because it says why a scan failed.
        self.process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                        encoding="utf-8", errors="replace")
        for line in self.process.stdout:
            print(f"  {line.rstrip()}", flush=True)
            for start, stage in STAGES.items():
                if line.startswith(start):
                    with self.lock:
                        self.stages[scan] = stage
        if self.process.wait() != 0:
            raise ModelError("the messages above say why.")
        convert(results / "model.glb", results / "model.rmm")


def make_handler(headsets, scans):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        timeout = 30

        def log_message(self, *_):
            pass

        def reply(self, status, text=""):
            body = text.encode()
            self.send_response(status)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            if status >= 400:
                # The request body may not have been read.
                self.send_header("Connection", "close")
            self.end_headers()
            self.wfile.write(body)

        def route(self):
            """Checks the headset, then returns (scan, rest of the path), or None after replying."""
            key, code = self.headers.get("X-RMScan-Key", ""), self.headers.get("X-RMScan-Code", "")
            if not KEY.fullmatch(key) or not CODE.fullmatch(code):
                self.reply(400)
            elif not headsets.check(key, code):
                self.reply(401)
            elif self.path == "/v1/hello":
                self.reply(200)
            else:
                parts = self.path.split("/", 4)
                if parts[:3] == ["", "v1", "scans"] and len(parts) > 3 and SCAN_ID.fullmatch(parts[3]):
                    return parts[3], parts[4] if len(parts) > 4 else ""
                self.reply(404)
            return None

        def do_GET(self):
            if not (request := self.route()):
                return
            scan, rest = request
            if rest == "":
                state, text = scans.state(scan)
                self.reply(200, f"{state}\n{text}\n")
            elif rest == "files":
                self.reply(200, "".join(f"{size} {name}\n" for name, size in scans.files(scan)))
            elif rest == "model" and scans.state(scan)[0] == "done":
                with open(scans.results(scan) / "model.rmm", "rb") as model:
                    self.send_response(200)
                    self.send_header("Content-Length", str(model.seek(0, 2)))
                    self.end_headers()
                    model.seek(0)
                    shutil.copyfileobj(model, self.wfile)
            else:
                self.reply(404)

        def do_PUT(self):
            if not (request := self.route()):
                return
            scan, rest = request
            size = self.headers.get("Content-Length", "")
            name = rest.removeprefix("files/")
            if not rest.startswith("files/") or not SCAN_FILE.fullmatch(name) or not size.isdecimal() or int(size) > MAX_FILE:
                self.reply(400)
            elif scans.state(scan)[0] != "missing":
                self.reply(409)
            else:
                scans.store(scan, name, self.rfile, int(size))
                self.reply(200)

        def do_POST(self):
            if not (request := self.route()):
                return
            scan, rest = request
            match = re.fullmatch(r"complete/(\d{1,6})", rest)
            if not match:
                self.reply(404)
            else:
                self.reply(200 if scans.finish(scan, int(match[1])) else 409)

    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        problem = sys.exception()
        if not isinstance(problem, (ConnectionError, TimeoutError)):  # Wi-Fi dropped; the headset tries again
            print(f"Problem with a request from the headset: {problem!r}", file=sys.stderr)


def answer_discovery(sock, port):
    while True:
        try:
            question, sender = sock.recvfrom(64)
            if question == DISCOVERY_QUESTION:
                sock.sendto(b"RMSCAN1 %d" % port, sender)
        except ConnectionResetError:
            pass  # Windows reports here that an earlier answer did not arrive


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Receive scans from the headset, build the models and send them back.")
    parser.add_argument("--folder", type=Path, default=Path.home() / "RMScan", help="where scans and models are kept")
    parser.add_argument("--scan-script", type=Path, default=here.parent / "reconstruct" / "scan.py",
                        help="the photos-to-model script")
    parser.add_argument("--scan-arguments", default="", metavar="TEXT",
                        help='extra options for that script, such as --scan-arguments="--detail fast"')
    parser.add_argument("--rebuild", action="append", default=[], metavar="SCAN", help="build this scan again")
    parser.add_argument("--usb", action="store_true", help="also accept the headset over a USB cable (needs adb)")
    parser.add_argument("--port", type=int, default=HTTP_PORT, help=argparse.SUPPRESS)
    args = parser.parse_args()

    if not args.scan_script.is_file():
        sys.exit(f"{args.scan_script} was not found. Put the reconstruct folder there or pass --scan-script.")
    for name in ("scans", "models"):
        (args.folder / name).mkdir(parents=True, exist_ok=True)
    headsets = Headsets(args.folder / "headsets.json")
    scans = Scans(args.folder, args.scan_script, shlex.split(args.scan_arguments))
    for scan in args.rebuild:
        if not SCAN_ID.fullmatch(scan) or scans.state(scan)[0] == "missing":
            sys.exit(f"There is no complete scan {scan} in {args.folder / 'scans'}.")
        scans.rebuild(scan)

    try:
        server = Server(("", args.port), make_handler(headsets, scans))
        discovery = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        discovery.bind(("", DISCOVERY_PORT))
    except OSError as problem:
        sys.exit(f"Could not start ({problem}). Is this program already running?")
    if args.usb:
        try:
            subprocess.run(["adb", "reverse", f"tcp:{HTTP_PORT}", f"tcp:{args.port}"], check=True)
        except (OSError, subprocess.CalledProcessError) as problem:
            sys.exit(f"The USB connection could not be set up: {problem}")

    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=answer_discovery, args=(discovery, args.port), daemon=True).start()
    threading.Thread(target=scans.run, daemon=True).start()
    print(f"Waiting for the headset. Scans and models go to {args.folder}. Press Ctrl+C to stop.", flush=True)
    try:
        while True:
            try:
                question = headsets.questions.get(timeout=0.5)  # a timeout, so that Ctrl+C works on Windows
            except queue.Empty:
                continue
            try:
                reply = input(f"\nA headset wants to connect. Does it show the code {question[1]}? [y/N] ")
            except EOFError:
                reply = ""
            headsets.answer(question, reply.strip().lower() in ("y", "yes"))
    except KeyboardInterrupt:
        if scans.process and scans.process.poll() is None:
            scans.process.terminate()
        print("\nStopped. An unfinished model starts again next time.")


if __name__ == "__main__":
    main()
