"""Runs receive.py against the headset's own transfer code, with a stand-in for scan.py.

Build quest-capture/build/transfer_test first (see quest-capture/README.md), then:
python tests/test_transfer.py PATH_TO_transfer_test MODEL.glb
"""

import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
PORT = 47911
SCAN = "20260131T120000Z"
STAND_IN = """
import shutil, sys, time
from pathlib import Path
capture, output = Path(sys.argv[1]), Path(sys.argv[2])
if (capture / "images/right/000001.jpg").read_bytes() == b"bad" and "--fixed" not in sys.argv:
    sys.exit("Stopped: these photos are bad.")
print("Comparing 10 photo pairs."); time.sleep(4)
print("Measuring depth in every photo."); time.sleep(4)
shutil.copy({glb!r}, output / "model.glb")
"""


def make_scan(root, scan, photo=None, pairs=30):
    folder = root / "captures" / scan
    for side in ("left", "right"):
        (folder / "images" / side).mkdir(parents=True)
        for n in range(1, pairs + 1):
            (folder / "images" / side / f"{n:06}.jpg").write_bytes(photo or os.urandom(1_500_000))
    (folder / "session.json").write_text("{}")
    (folder / "frames.jsonl").write_text("{}\n")


def same_files(a, b):
    names = [p.relative_to(a) for p in a.rglob("*") if p.is_file()]
    return names and all((a / n).read_bytes() == (b / n).read_bytes() for n in names)


class Computer:
    def __init__(self, folder, script, *arguments, answer="y\n"):
        self.log = open(folder / "log.txt", "a+")
        self.process = subprocess.Popen(
            [sys.executable, "-u", HERE.parent / "receive.py", "--folder", folder, "--scan-script", script, "--port", str(PORT), *arguments],
            stdin=subprocess.PIPE, stdout=self.log, stderr=subprocess.STDOUT, text=True)
        self.process.stdin.write(answer)
        self.process.stdin.flush()
        for _ in range(100):
            try:
                socket.create_connection(("127.0.0.1", PORT), 0.2).close()
                return
            except OSError:
                time.sleep(0.1)
        raise RuntimeError("receive.py did not start")

    def stop(self):
        self.process.send_signal(signal.SIGINT)
        assert self.process.wait(10) == 0


def headset(program, root, code, *scan, usb=True, discovery=1, timeout=60):
    result = subprocess.run([program, root, code, str(discovery), str(PORT if usb else 1), *scan],
                            stdout=subprocess.PIPE, text=True, timeout=timeout)
    assert result.returncode == 0, result
    print("  headset showed:", " | ".join(line for line in result.stdout.splitlines() if line))
    return result.stdout


def status_of(path, key=None, method="GET", data=None):
    headers = {"X-RMScan-Key": key, "X-RMScan-Code": "9999"} if key else {}
    try:
        return urllib.request.urlopen(urllib.request.Request(f"http://127.0.0.1:{PORT}{path}", data, headers, method=method)).status
    except urllib.error.HTTPError as problem:
        return problem.code


def main():
    program, glb = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    with tempfile.TemporaryDirectory() as temporary:
        root, folder = Path(temporary) / "headset", Path(temporary) / "computer"
        root.mkdir()
        folder.mkdir()
        script = Path(temporary) / "scan.py"
        script.write_text(STAND_IN.replace("{glb!r}", repr(str(glb))))

        print("First connection, transfer and model")
        make_scan(root, SCAN)
        computer = Computer(folder, script)
        shown = headset(program, root, "4821", SCAN)
        for text in ("CODE 4821, ALLOW ON PC", "SENDING SCAN", "PLACING PHOTOS", "MEASURING DEPTH", f"ARRIVED {SCAN}"):
            assert text in shown, text
        assert "Does it show the code 4821?" in (folder / "log.txt").read_text()
        assert same_files(root / "captures" / SCAN, folder / "scans" / SCAN)
        assert (root / "models" / f"{SCAN}.rmm").read_bytes() == (folder / "models" / SCAN / "model.rmm").read_bytes()

        print("Requests that must be refused")
        key = json.loads((folder / "headsets.json").read_text())[0]
        assert status_of(f"/v1/scans/{SCAN}") == 400
        assert status_of(f"/v1/scans/{SCAN}", "0" * 32) == 401
        assert status_of(f"/v1/scans/{SCAN}", key) == 200
        for path in ("/v1/scans/../../x/files/session.json", f"/v1/scans/{SCAN}/files/../../x", "/v1/scans/20260131T120009Z/files/a.py"):
            assert status_of(path, key, "PUT", b"x") in (400, 404), path
        assert status_of(f"/v1/scans/{SCAN}/files/session.json", key, "PUT", b"x") == 409  # already complete

        print("An upload that was cut off continues, found by broadcast")
        second = "20260131T130000Z"
        make_scan(root, second)
        there = folder / "scans" / second / "images" / "left"
        there.mkdir(parents=True)
        shutil.copy(root / "captures" / second / "images/left/000001.jpg", there)
        (there / "000002.jpg").write_bytes(b"cut")
        kept = (there / "000001.jpg").stat().st_mtime_ns
        try:
            shown = headset(program, root, "4821", second, usb=False, discovery=47810)
        except subprocess.TimeoutExpired:
            print("  no broadcast on this machine, using the USB route")
            shown = headset(program, root, "4821")
        assert "CODE" not in shown and same_files(root / "captures" / second, folder / "scans" / second)
        assert (there / "000001.jpg").stat().st_mtime_ns == kept

        print("Both programs stop while a model is being built")
        third = "20260131T140000Z"
        make_scan(root, third)
        try:
            headset(program, root, "4821", third, timeout=4)
            raise AssertionError("the model came too early")
        except subprocess.TimeoutExpired:
            pass
        computer.stop()
        computer = Computer(folder, script)
        assert f"ARRIVED {third}" in headset(program, root, "4821")

        print("A failed scan arrives after it is built again")
        fourth = "20260131T150000Z"
        make_scan(root, fourth, b"bad")
        running = subprocess.Popen([program, root, "4821", "1", str(PORT), fourth], stdout=subprocess.PIPE, text=True)
        for line in running.stdout:
            if "SCAN FAILED, SEE COMPUTER" in line:
                break
        computer.stop()
        assert "these photos are bad" in (folder / "log.txt").read_text()
        computer = Computer(folder, script, "--rebuild", fourth, "--scan-arguments=--fixed")
        assert f"ARRIVED {fourth}" in running.communicate(timeout=60)[0]

        print("A headset that is refused gets nothing")
        stranger = Path(temporary) / "stranger"
        stranger.mkdir()
        make_scan(stranger, SCAN.replace("12", "16", 1), pairs=1)
        computer.stop()
        computer = Computer(folder, script, answer="n\n")
        try:
            headset(program, stranger, "1111", SCAN.replace("12", "16", 1), timeout=6)
            raise AssertionError("it was accepted")
        except subprocess.TimeoutExpired:
            pass
        assert len(json.loads((folder / "headsets.json").read_text())) == 1
        assert len(list((folder / "scans").iterdir())) == 4
        computer.stop()
    print("All checks passed.")


if __name__ == "__main__":
    main()
