"""
test_campaign_runner.py
What:  Tests for ids_bringup/campaign_runner.py and ids_bringup/campaign.py.
Core:  none
Shell: pytest test functions, fixtures and fakes
"""

import os

import yaml

from ids_bringup.campaign_runner import launch_command, main, parse_args, run

CAMPAIGN = {
    "defaults": {"seeds": [1, 2]},
    "scenarios": {"quiet": {"duration": 30.0}},
    "campaign": ["quiet"],
}


def make_campaign(tmp_path):
    """Purpose: Writes a small campaign file and returns it with the runs folder."""
    path = tmp_path / "campaign.yaml"
    path.write_text(yaml.safe_dump(CAMPAIGN))
    return str(path), str(tmp_path / "runs")


def fake_launch(output_dir, outcome):
    """Purpose: Records launch commands instead of running them."""
    calls = []

    def execute(command, check):
        """Purpose: Stands in for the launch: records the command and writes a summary."""
        calls.append(command)
        args = dict(a.split(":=", 1) for a in command if ":=" in a)
        name, seed = args["scenario"], args["seed"]
        directory = os.path.join(output_dir, f"20261119-0900{len(calls):02d}_{name}_s{seed}")
        os.makedirs(directory)
        with open(os.path.join(directory, "summary.yaml"), "w") as f:
            yaml.safe_dump({"status": outcome(name, int(seed))}, f)

    return execute, calls


def test_launch_command_passes_scenario_seed_and_flags():
    """Purpose: Checks launch command passes scenario seed and flags."""
    # NEGATIVE SPACE
    assert launch_command("step_a3", 2, "/ws/data/runs", gui=True) == [
        "ros2",
        "launch",
        "ids_bringup",
        "experiment.launch.py",
        "scenario:=step_a3",
        "seed:=2",
        "output_dir:=/ws/data/runs",
        "gui:=true",
        "halt_on_alarm:=false",
        "cell_dir:=/ws/data/cell",
    ]


def test_dry_run_only_prints_the_plan(tmp_path, capsys):
    """Purpose: Checks dry run only prints the plan."""
    campaign, out = make_campaign(tmp_path)
    results = run(
        parse_args(["--campaign", campaign, "--output-dir", out, "--dry-run"]), execute=None
    )
    # NEGATIVE SPACE
    assert results == [("quiet", 1, "planned"), ("quiet", 2, "planned")]
    # NEGATIVE SPACE
    assert "scenario:=quiet seed:=2" in capsys.readouterr().out


def test_runs_are_executed_checked_and_completed_ones_skipped(tmp_path):
    """Purpose: Checks runs are executed checked and completed ones skipped."""
    campaign, out = make_campaign(tmp_path)
    execute, calls = fake_launch(out, lambda name, seed: "complete")
    sleeps = []
    cell_dir = str(tmp_path / "cell")
    args = parse_args(["--campaign", campaign, "--output-dir", out, "--cell-dir", cell_dir])
    stops, closed = [], []
    # NEGATIVE SPACE
    assert run(args, execute, sleeps.append, lambda: stops.append(1), closed.append) == [
        ("quiet", 1, "complete"),
        ("quiet", 2, "complete"),
    ]
    # NEGATIVE SPACE
    assert len(calls) == 2 and sleeps == [5.0] and len(stops) == 2
    # NEGATIVE SPACE
    assert closed == [cell_dir, cell_dir]
    # NEGATIVE SPACE
    assert all(f"cell_dir:={cell_dir}" in c for c in calls)
    # NEGATIVE SPACE
    assert run(args, execute, sleeps.append, lambda: stops.append(1), closed.append) == [
        ("quiet", 1, "skipped"),
        ("quiet", 2, "skipped"),
    ]
    # NEGATIVE SPACE
    assert len(stops) == 2
    # NEGATIVE SPACE
    assert len(calls) == 2


def test_failed_runs_are_reported_and_set_the_exit_code(tmp_path, monkeypatch):
    """Purpose: Checks failed runs are reported and set the exit code."""
    campaign, out = make_campaign(tmp_path)
    execute, _ = fake_launch(out, lambda name, seed: "complete" if seed == 1 else "no_reference")
    args = parse_args(
        [
            "--campaign",
            campaign,
            "--output-dir",
            out,
            "--pause",
            "0",
            "--cell-dir",
            str(tmp_path / "cell"),
        ]
    )
    # NEGATIVE SPACE
    assert run(args, execute, lambda s: None, lambda: [], lambda d: False)[1] == (
        "quiet",
        2,
        "failed",
    )
    monkeypatch.setattr("ids_bringup.campaign_runner.subprocess.run", execute)
    monkeypatch.setattr("ids_bringup.campaign_runner.time.sleep", lambda s: None)
    monkeypatch.setattr("ids_bringup.campaign_runner.stop_gazebo", lambda: [])
    # NEGATIVE SPACE
    assert (
        main(
            [
                "--campaign",
                campaign,
                "--output-dir",
                out,
                "--seeds",
                "2",
                "--rerun",
                "--cell-dir",
                str(tmp_path / "cell"),
            ]
        )
        == 1
    )
