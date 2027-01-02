"""The C++ boundary used by the Python simulators and course."""

import csv
import ctypes
import os
import subprocess
from pathlib import Path

import numpy as np
import pytest

from pendulum_lab.link import Controller, Drive, Observer, Server, load_library
from pendulum_lab.robot import MODES, PERIOD, SUBSTEPS, repository

LIBRARY = Path(os.getenv("PENDULUM_TEST_LIBRARY", repository() / "build/libpendulum_c.so"))
pytestmark = pytest.mark.skipif(not LIBRARY.exists(), reason="build pendulum_c first")


def test_contract_agrees_on_clock_and_mode_numbers():
    library = load_library(LIBRARY)
    assert library.pendulum_period_us() == PERIOD * 1e6 == 4000
    assert PERIOD / SUBSTEPS == 0.0005
    for i, name in enumerate(MODES, 1):
        assert library.pendulum_mode_name(i).decode() == name
    for i in (0, 4, 257, -255):
        assert library.pendulum_mode_name(i) == b"unknown"


def test_bad_buffers_are_rejected_before_native_access():
    with Controller("pid", library=LIBRARY) as law, Observer(LIBRARY) as observer:
        for state in (np.zeros(3), np.zeros(5), np.zeros((2, 2))):
            with pytest.raises(ctypes.ArgumentError):
                law.compute(state, np.zeros(6))
        with pytest.raises(ctypes.ArgumentError):
            law.compute(np.zeros(4), np.zeros(4))
        with pytest.raises(ctypes.ArgumentError):
            observer.update(np.zeros(2), np.zeros(1))
        with pytest.raises(RuntimeError, match="finite"):
            observer.reset(np.array([np.nan, 0]))
        observer.reset(np.zeros(2))
        assert np.isfinite(observer.update(np.zeros(2), np.zeros(2))).all()
    with pytest.raises(RuntimeError, match="closed"):
        law.reset()


def test_bad_input_does_not_poison_integral_or_next_cycle():
    state = np.zeros(4)
    command = np.array([0.0, 0.0, 0.2, -0.3, 0.01, 0.02])
    bad = command.copy()
    bad[3] = np.inf
    with Drive(LIBRARY) as drive, Drive(LIBRARY) as fresh:
        for step in (0.0, -0.01, np.inf, np.nan):
            with pytest.raises(RuntimeError, match="step"):
                drive.torque("velocity", command, state, step)
        with pytest.raises(RuntimeError, match="finite"):
            drive.torque("velocity", bad, state)
        with pytest.raises(RuntimeError, match="mode"):
            drive._call("torque", 257, command, state, PERIOD, np.zeros(2))
        np.testing.assert_array_equal(
            drive.torque("velocity", command, state), fresh.torque("velocity", command, state)
        )


def test_server_requires_requested_time_and_exact_step():
    with Server(0, LIBRARY) as server:
        with pytest.raises(ValueError, match="microseconds"):
            server.tick(np.zeros(4), 0.0005004)
        with pytest.raises(RuntimeError, match="step"):
            server.tick(np.zeros(4), 0.0005)
        assert server.waiting()


@pytest.mark.parametrize(("controller", "mode"), [("pid", "torque"), ("cascade", "position")])
def test_rig_trace_preserves_supervisor_decisions(controller, mode, tmp_path):
    rig = LIBRARY.with_name("pendulum_rig")
    if not rig.exists():
        pytest.skip("build pendulum_rig first")
    log = tmp_path / "trace.csv"
    subprocess.run(
        [rig, "--backend", "sim", "--headless", "1", "--controller", controller, "--log", log],
        check=True,
        timeout=30,
    )
    with log.open() as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 350  # 100 setup cycles and 1 s of tour.
    assert [int(row["time_us"]) for row in rows] == list(range(10000, 1410000, 4000))
    assert [row["drive_action"] for row in rows].count("enter_closed_loop") == 1
    active = rows[100:]
    assert all(row["mode"] == "active" and row["faults"] == "none" for row in active)
    assert all(row["drive_action"] == "run" for row in active)
    assert all(row["requested_mode"] == row["command_mode"] == mode for row in active)
    for link in ("upper", "lower"):
        effort = np.array([float(row[f"{link}_command_nm"]) for row in active])
        assert np.max(np.abs(effort)) <= 0.40000001
        assert np.max(np.abs(np.diff(effort))) <= 0.16000001
        if mode == "position":
            assert abs(float(active[-1][f"{link}_command_rad"])) > 0.1
        else:
            np.testing.assert_array_equal(
                effort, [float(row[f"{link}_torque_nm"]) for row in active]
            )
