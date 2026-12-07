"""End-to-end scenarios: simulator + AI captain <-> supervisor over UDP, in real time.

By default the host (POSIX) supervisor is started locally. To test the QNX build, start it on
the target first and pass its address:  SUPERVISOR=192.168.122.50 pytest tests/test_scenarios.py
(arm it on the target with:  echo arm > /dev/maritime-supervisor).
"""
import math
import os
import subprocess
import sys
import time
from argparse import Namespace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "simulator"))
import sim  # noqa: E402

REMOTE = os.environ.get("SUPERVISOR")


@pytest.fixture
def supervisor():
    if REMOTE:
        yield REMOTE
        return
    exe = ROOT / "build" / "maritime-supervisor-posix"
    if not exe.exists():
        pytest.skip("build the host supervisor first: cmake -B build && cmake --build build")
    proc = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    proc.stdin.write("arm\n")
    proc.stdin.flush()
    time.sleep(0.2)
    yield "127.0.0.1"
    proc.kill()
    proc.wait()


def go(scenario, address, duration=30.0, direct=False):
    return sim.run(Namespace(scenario=scenario, supervisor=address, duration=duration, view=False,
                             log=None, direct=direct))


def at(rows, t):
    return next(r for r in rows if r["t"] >= t)


def test_nominal_rescue(supervisor):
    rows = go("nominal", supervisor, duration=40.0)
    assert rows[-1]["phase"] == "RESCUE"
    assert {r["state"] for r in rows[-500:]} <= {"ARMED"}


def test_captain_freeze_stops_the_boat(supervisor):
    rows = go("captain-freeze", supervisor, duration=14.0)
    stopped = [r for r in rows if r["t"] > 8.0 and r["state"] == "SAFE_STOP"]
    assert stopped and stopped[0]["t"] < 8.0 + 0.15 + 0.05  # captain timeout + one output period
    assert all(r["left"] == 0 and r["right"] == 0 for r in rows if r["t"] > stopped[0]["t"])
    assert rows[-1]["speed"] < 0.3


def test_captain_freeze_without_supervisor_keeps_going():
    rows = go("captain-freeze", "127.0.0.1", duration=14.0, direct=True)
    assert rows[-1]["speed"] > 1.5


def test_obstacle_avoided(supervisor):
    rows = go("obstacle", supervisor)
    assert any("obstacle" in r["reasons"] for r in rows)
    assert not any(0 <= r["sonar"] < 0.3 for r in rows)


def test_obstacle_hit_without_supervisor():
    rows = go("obstacle", "127.0.0.1", direct=True)
    assert any(0 <= r["sonar"] < 0.3 for r in rows)


def test_runaway_clamped_and_fenced(supervisor):
    rows = go("runaway", supervisor, duration=90.0)
    assert max(abs(r["left"]) for r in rows) <= 1.0
    assert max(math.hypot(r["x"], r["y"]) for r in rows) < sim_fence() + 15


def test_gps_loss_degrades(supervisor):
    rows = go("gps-loss", supervisor, duration=16.0)
    mid = at(rows, 10.0)
    assert mid["state"] == "DEGRADED" and "no-gps-fix" in mid["reasons"]
    assert abs(mid["left"]) <= 0.3 + 1e-6
    assert at(rows, 15.5)["state"] == "ARMED"


def test_garbage_commands_rejected(supervisor):
    rows = go("garbage", supervisor, duration=12.0)
    assert {r["state"] for r in rows if r["t"] > 3} == {"ARMED"}


def sim_fence():
    return 150.0
