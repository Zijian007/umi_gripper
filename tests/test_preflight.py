"""Public offline checks and normalized motion on a simulated serial bus."""

import os
from pathlib import Path

import pytest

from tests.support import fake_bus_at_midpoint, write_calibration
from umi_gripper import Gripper, preflight_umi_ports, session
from umi_gripper.config import ConfigError


@pytest.mark.skipif(os.name != "posix", reason="POSIX device permissions")
def test_missing_port_and_permission_diagnostics(tmp_path, monkeypatch):
    with pytest.raises(FileNotFoundError, match="ttyMissing"):
        preflight_umi_ports({"left": tmp_path / "ttyMissing"})
    port = Path(os.devnull)
    preflight_umi_ports({"left": port})

    def deny(path, mode):
        assert path == port and mode == os.R_OK | os.W_OK
        return False

    monkeypatch.setattr(os, "access", deny)
    with pytest.raises(PermissionError) as exc:
        preflight_umi_ports({"left": port})
    assert all(s in str(exc.value) for s in ("left", str(port), port.group(), "dialout"))


@pytest.mark.parametrize("contents", [
    "{", "[]", "{}", '{"open_rad":1}', '{"open_rad":1,"closed_rad":1.0}',
    '{"open_rad":true,"closed_rad":0}', '{"open_rad":0,"closed_rad":NaN}',
])
def test_invalid_calibration(tmp_path, contents):
    path = tmp_path / "left.json"
    path.write_text(contents)
    with pytest.raises(ConfigError):
        preflight_umi_ports({"left": os.devnull}, {"left": path})


def test_radian_and_native_calibrations(tmp_path):
    path = tmp_path / "calibration.json"
    path.write_text('{"open_rad":0.7,"closed_rad":-0.2}')
    preflight_umi_ports({"left": os.devnull}, {"left": str(path)})
    write_calibration(path, port=os.devnull)
    preflight_umi_ports({"right": os.devnull}, {"right": path})
    with pytest.raises(ConfigError, match="not calibrated"):
        preflight_umi_ports({"left": os.devnull}, {"left": path})
    with pytest.raises(ConfigError, match="does not match"):
        write_calibration(path, port=tmp_path / "different")
        preflight_umi_ports({"right": os.devnull}, {"right": path})
    write_calibration(path, port=os.devnull, open_position_steps=2000)
    with pytest.raises(ConfigError, match="span"):
        preflight_umi_ports({"right": os.devnull}, {"right": path})


def test_normalized_feedback_and_opening_stall_holds_current_position(tmp_path, monkeypatch):
    path = write_calibration(tmp_path / "calibration.json", opening_stall_window_s=0.05)
    bus = fake_bus_at_midpoint("/dev/ttyUMI_TEST", 1_000_000)
    monkeypatch.setattr(session, "ServoBus", lambda port, baudrate: bus)
    with Gripper.open(channel=1, config_path=path) as gripper:
        assert gripper.read_normalized() == 0.5
        for target, position in ((0.0, 1000), (1.0, 2000), (0.375, 1375)):
            gripper.set_target(target)
            assert gripper.wait(timeout=2).state == "arrived"
            assert bus.positions[2] == position
            assert gripper.read_normalized() == target
        for invalid in (-0.1, 1.1, float("nan")):
            with pytest.raises(ValueError):
                gripper.set_target(invalid)
        bus.stalled = True
        gripper.set_target(0.0)
        assert gripper.wait(timeout=2).state == "blocked"
        assert gripper.read_normalized() == 0.375
        assert [cmd[2] for cmd in bus.commands if cmd[0] == "position"][-2:] == [1000, 1375]
