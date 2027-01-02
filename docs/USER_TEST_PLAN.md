# User test plan for v2.0

These are the first full runs of the v2.0 cell. None of them has been done yet. "Expect" lines say what should happen. They are not results.

> [!IMPORTANT]
> Tests 8 and 9 can run, but their detection times and false alarms cannot be scored yet. The reason is in [v2.0.md, section 9](v2.0.md#9-problems-found-before-the-first-full-run).

Run the tests in order and stop at the first one that fails. Commands marked **PC** run in the repository root. Commands marked **robot**, **ids** or **attacker** run inside that container, for example after `docker compose exec robot bash`. In each container, run `source /ws/install/setup.bash` first once test 3 is done.

## 1. Build the images

1. **PC:** `docker compose build robot ids plc`

Expect: three images build without errors. The first `plc` build is slow.

## 2. Make the keys and start the containers

If this machine has build volumes from an older version, remove the `thesis_robot_*` and `thesis_ids_*` volumes first. They can keep old programs.

1. **PC:** on Linux only, `mkdir -p data/cell keystore`
2. **PC:** `docker compose run --rm keystore`
3. **PC:** `docker compose up -d`
4. **PC:** `docker compose ps`

Run step 2 even if `keystore/` has keys from an older version. It updates the permissions and keeps the certificate authority.

Expect: 7 containers are up: `robot`, `plc`, `attacker`, `ids`, `eng-ws`, `hmi` and `range`.

## 3. Build the workspace

1. **robot:** `cd /ws && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`
2. **ids:** `cd /ws && colcon build --packages-ignore iiwa_sim --packages-up-to ids_ros ot_bridge ids_security --cmake-args -DCMAKE_BUILD_TYPE=Release`

`iiwa_sim` needs Gazebo, which the `ids` image does not have.

On a machine with little free memory, put `MAKEFLAGS=-j1` before `colcon build` and add `--executor sequential`.

Expect: every package finishes and none fails.

## 4. Run the unit tests

1. **robot:** `cd /ws && colcon test`
2. **robot:** `colcon test-result --verbose`
3. **robot:** `python3 -m pytest /ws/analysis/tests`

Expect: 0 errors and 0 failures. Write down the number of tests.

## 5. Check the PLC and the keys

1. **PC:** open `http://localhost:8081/state`
2. **robot:** `ros2 run ids_security check_keystore`
3. **ids:** `ros2 run ids_security check_keystore`

Expect: the page shows `"connected": true`, and each key check passes. The PLC program only runs during a run, so the HMI shows it as stopped here.

## 6. Calibrate (130 s, seed 1)

Skip this if `data/calibration/` has files that the detector accepts. It refuses files made with other settings.

1. **ids:** `ros2 launch ids_ros ids.launch.py run_mode:=calibrate`
2. **robot:** `ros2 launch ids_bringup experiment.launch.py scenario:=calibration seed:=1 require_agents:=false`

Expect: `data/calibration/ids_v2.yaml` and `ids_thesis.yaml` are written.

## 7. Nominal run (600 s, seed 1)

1. **ids:** `ros2 launch ids_ros ids.launch.py`
2. **robot:** `ros2 launch ids_bringup experiment.launch.py scenario:=nominal seed:=1 require_agents:=false`

Leave the detector running for tests 8 and 9.

Expect: `summary.yaml` has `status: complete`, no warnings and no alarms. Watch joint a6: a v1.6 run had false alarms there.

## 8. Position shift on joint a4 (180 s, seed 1)

1. **attacker:** `ros2 run ids_bringup cell_agent attacker`
2. **robot:** `ros2 launch ids_bringup experiment.launch.py scenario:=step_a4 seed:=1`

Leave the attacker agent running for test 9.

Expect: `status: complete`, and the first alarm comes after the attack starts at 120 s. The alarm also pauses the PLC program until the end of the run.

## 9. Halt through the PLC alarm (180 s, seed 1)

1. **robot:** `ros2 launch ids_bringup experiment.launch.py scenario:=halt_step_a4 seed:=1`

Expect: after the alarm the PLC program pauses, the HMI shows the alarm, and the arm holds still to the end.

## 10. Score the runs

1. **robot:** `cat /ws/data/runs/RUN_FOLDER/summary.yaml`
2. **robot:** `python3 -m ids_evaluation evaluate RUN_FOLDERS --out /ws/data/eval_v20`

Replace `RUN_FOLDER` and `RUN_FOLDERS` with the folders from tests 7 to 9.

Expect: `report.md`, `events.csv` and `runs.csv` in `data/eval_v20/`, and `halt.csv` for test 9.

Put the measured results in the README table, [v2.0.md](v2.0.md) and the [changelog](CHANGELOG.md), good or bad.
