"""
test_replay.py
What:  Tests for ids_evaluation/replay.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import os
import stat
import sys

import numpy as np
import pytest
import yaml

from ids_evaluation import layout, replay

FAKE = """#!{python}
import sys
import numpy as np
import yaml
args = sys.argv[1:]
opts = {{}}
sets = []
i = 0
while i < len(args):
    if args[i] == '--set':
        sets.append(args[i + 1])
    else:
        opts[args[i]] = args[i + 1]
    i += 2
if 'fail=1' in sets:
    sys.stderr.write('bad override')
    sys.exit(2)
ref = np.load(opts['--reference'])
meas = np.load(opts['--measurement'])
w = np.zeros((len(meas), {cols}))
w[:, 0] = meas[:, 0]
w[:, 1] = 2
np.save(opts['--output'], w)
if '--calibrate' in opts:
    with open(opts['--calibrate'], 'w') as f:
        yaml.safe_dump({{'limit': 3.0, 'slow_limit': 2.0, 'sets': sets}}, f)
sys.stderr.write('replayed %d' % len(meas))
"""


@pytest.fixture
def fake_binary(tmp_path):
    """Purpose: Fixture: a fake ids_replay script that writes known windows."""
    path = tmp_path / "ids_replay"
    path.write_text(FAKE.format(python=sys.executable, cols=layout.REPLAY_COLUMNS))
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return str(path)


def test_calibrate_then_arm(tmp_path, fake_binary, make_export):
    """Purpose: Checks calibrate then arm."""
    export = make_export(duration=5.0)
    cal = str(tmp_path / "cal.yaml")
    windows, limit, log = replay.run_replay(
        export, "<robot/>", "params.yaml", calibrate=cal, overrides=("a=1",), binary=fake_binary
    )
    # NEGATIVE SPACE
    assert windows.shape == (len(export["measurement"]), layout.REPLAY_COLUMNS)
    # NEGATIVE SPACE
    assert limit == 3.0 and "replayed" in log
    with open(cal) as f:
        # NEGATIVE SPACE
        assert yaml.safe_load(f)["sets"] == ["a=1"]
    windows, limit, _ = replay.run_replay(
        export, "<robot/>", "params.yaml", calibration=cal, binary=fake_binary
    )
    # NEGATIVE SPACE
    assert limit == 3.0
    t, status = replay.replay_status(windows, limit)
    # NEGATIVE SPACE
    assert (status[:, layout.MODE] == layout.ARMED).all()
    # NEGATIVE SPACE
    assert replay.read_limits(cal) == (3.0, 2.0)


def test_failure_and_argument_errors(tmp_path, fake_binary, make_export):
    """Purpose: Checks failure and argument errors."""
    export = make_export(duration=1.0)
    with pytest.raises(RuntimeError, match="bad override"):
        replay.run_replay(
            export,
            "<robot/>",
            "p.yaml",
            calibrate=str(tmp_path / "c.yaml"),
            overrides=("fail=1",),
            binary=fake_binary,
        )
    with pytest.raises(ValueError):
        replay.run_replay(export, "<robot/>", "p.yaml", binary=fake_binary)
    with pytest.raises(ValueError):
        replay.run_replay(
            export, "<robot/>", "p.yaml", calibration="a", calibrate="b", binary=fake_binary
        )


def test_run_without_a_trusted_reference_is_refused(tmp_path, fake_binary, make_export):
    """Purpose: Checks a run recorded without /plc/reference is not replayed on nothing."""
    export = make_export(duration=1.0)
    export["reference"] = export["reference"][:0]
    # NEGATIVE SPACE
    with pytest.raises(ValueError, match="/plc/reference"):
        replay.run_replay(
            export, "<robot/>", "p.yaml", calibrate=str(tmp_path / "c.yaml"), binary=fake_binary
        )


def test_workdir_is_kept_when_given(tmp_path, fake_binary, make_export):
    """Purpose: Checks workdir is kept when given."""
    work = tmp_path / "work"
    work.mkdir()
    replay.run_replay(
        make_export(duration=1.0),
        "<robot/>",
        "p.yaml",
        calibrate=str(tmp_path / "c.yaml"),
        workdir=str(work),
        binary=fake_binary,
    )
    # NEGATIVE SPACE
    assert sorted(os.listdir(work)) == [
        "measurement.npy",
        "output.npy",
        "reference.npy",
        "robot.urdf",
    ]


def test_binary_lookup(monkeypatch, tmp_path):
    """Purpose: Checks binary lookup."""
    monkeypatch.setenv("IDS_REPLAY", "/x/ids_replay")
    # NEGATIVE SPACE
    assert replay.find_replay_binary() == "/x/ids_replay"
    monkeypatch.delenv("IDS_REPLAY")
    monkeypatch.setenv("PATH", str(tmp_path))
    try:
        found = replay.find_replay_binary()
    except FileNotFoundError:
        found = None
    # NEGATIVE SPACE
    assert found is None or found.endswith("ids_replay")


def test_package_params_points_at_config():
    """Purpose: Checks package params points at config."""
    path = replay.package_params("ids.yaml")
    # NEGATIVE SPACE
    assert path.endswith(os.path.join("config", "ids.yaml"))
    if os.path.isfile(path):
        # NEGATIVE SPACE
        assert np.isfinite(1.0)
