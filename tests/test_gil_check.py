"""tools/gil_check.py, and that the client patch covers the calls it was written for. No CARLA needed."""
import ctypes
import re
import socket
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from tools import gil_check as gc      # noqa: E402


@pytest.mark.skipif(sys.platform == "win32", reason="usleep")
def test_tells_a_call_that_keeps_pythons_lock_from_one_that_frees_it():
    wait = 300_000
    keeps, frees = ctypes.PyDLL(None).usleep, ctypes.CDLL(None).usleep     # PyDLL calls with the lock held
    assert gc.verdict(*gc.longest_gap(lambda: keeps(wait))[:2], 0.3) == "HELD"
    assert gc.verdict(*gc.longest_gap(lambda: frees(wait))[:2], 0.3) == "free"
    assert gc.verdict(*gc.longest_gap(lambda: 1)[:2], 0.3) == "no wait"


def test_relay_holds_the_answers_back_only():
    server = socket.create_server(("127.0.0.1", 0))
    came = []

    def echo():
        c, _ = server.accept()
        while True:
            d = c.recv(100)
            if not d:
                return
            came.append(time.monotonic())
            c.sendall(d.upper())
    threading.Thread(target=echo, daemon=True).start()
    port, hold, proc = gc.start_relay("127.0.0.1", server.getsockname()[1])
    try:
        c = socket.create_connection(("127.0.0.1", port), timeout=20)
        c.sendall(b"first")
        assert c.recv(100) == b"FIRST"
        hold.value = 0.5
        t = time.monotonic()
        c.sendall(b"second")
        assert c.recv(100) == b"SECOND"
        assert time.monotonic() - t >= 0.49
        assert came[1] - t < 0.4
    finally:
        proc.terminate()
        server.close()


def _patch():
    return (ROOT / "unreal/patches/PythonAPI_ReleaseGIL.patch").read_text(encoding="utf-8")


@pytest.mark.parametrize("name", [
    "GroundProjection", "ProjectPoint", "CastRay", "GetVehiclesLightStates", "GetLevelBBs", "GetEnvironmentObjects",
    "GetBonesTransform", "GetBoneWorldTransforms", "GetComponentWorldTransform", "GetWheelSteerAngle", "GetWorld",
    "GetGroupTrafficLights", "GetLightBoxes", "GetAllLights"])
def test_patch_frees_the_lock_of(name):
    new = [line for line in _patch().splitlines() if line.startswith("+")]
    assert any("WITHOUT_GIL" in line and re.search(rf"\b{name}\b", line) for line in new)


def test_patch_makes_python_objects_only_with_the_lock_held():
    """In the new list macros the request has a lambda of its own (it frees the lock); append comes after it."""
    text = "\n".join(line[1:] for line in _patch().splitlines() if line.startswith("+"))
    macros = re.findall(r"#define CALL_RETURNING_LIST_WITHOUT_GIL\w*\(.*?\n    }\n", text, re.S)
    assert len(macros) == 3
    for m in macros:
        assert "ReleaseGIL" not in m and m.index("CONST_CALL_WITHOUT_GIL") < m.index("result.append")
