# Contributing

Thank you for helping. This project is a research testbed: a change is only useful if its effect on detection can be measured and reproduced. The rules below keep it that way.

## Branches and releases

- `main` and `original-dissertation` are the only permanent branches. `main` holds the current code. `original-dissertation` holds the dissertation code as submitted and is never changed.
- Each new attack gets a short branch from `main`, such as `attack/<name>`. When CI is green it is merged into `main` and deleted. It gets no new tag or version.
- Releases are tags: `v1.0.0`, `v1.2.0`, `v1.4.0`, `v1.6.0` and `v2.0.0`. Tags are never moved. v1.8 has no tag of its own; its work is part of v2.0.0.
- `v1.0.0` is the same commit as `original-dissertation`.
- Every release has a short spec, an implementation, a test phase in Gazebo (at least the regression set in `docs/TESTING.md`), and documentation. Record what changed in `CHANGELOG.md`.

## Environment

Work inside the containers (`docker compose up -d robot ids` from the repository root, then VS Code "Reopen in Container" or `docker compose exec`). Build with `colcon build`; never commit `build/`, `install/`, `log/`, `data/` or `keystore/`. Only ROS 2 and Gazebo packages go in `src/`; offline tools go in `analysis/`, the PLC program in `plc/`, container files in `.devcontainer/`.

## Style

| Language | Rule | Tool |
|---|---|---|
| C++ | Google base, 4-space indent, 100 columns | clang-format 18 (`.clang-format`); clang-tidy (`.clang-tidy`) for linting |
| Python | Black, 99 columns, compact (no magic trailing comma) | Black and Ruff (`pyproject.toml`) |
| All | UTF-8, LF line endings, 4-space indent, final newline | `.editorconfig`, `.gitattributes` |

Install the commit hook once per clone (`pip install pre-commit==4.7.0 && pre-commit install`); it runs every formatter and linter before each commit, and CI runs the same hooks.

**Numbers.** No raw numbers in `.py`, `.cpp` or `.hpp` files: every value lives in `params.yaml`, under `tunable` (safe to change for experiments) or `fixed` (do not touch), and the code reads it through `testbed_params` (`load(...)` in Python, the generated `<package>/params.hpp` in C++). Exempt: 0, 1 and -1, indices, pure maths constants, standards constants and test data.

**Code files.** Each file starts with a short header (`What:` the file's job, `Core:` the pure logic, `Shell:` the parts that touch ROS, files or the network). Each function carries a docstring (Python) or Doxygen block (C++) with `Purpose`, `Input`, `Output`, `Complexity` and `Hazards`. Inline comments are only the style tags `CONTRACT` (input checks at the top of a function), `TYPED` (above a struct or enum) and `NEGATIVE SPACE`. Keep comments in plain English, ASCII only (ROS message generation and some tools reject other characters), and never put `--` or `${...}` inside an XML or xacro comment.

**Config and setup files.** A one-line header saying why the file exists. Config files (YAML, XML, CMake) use section markers; setup files (Dockerfiles, ignore files, `pyproject.toml`, `requirements.txt`, the formatter configs) use `Baseline` and `Project additions` sections, and each line or block is tagged `:ST:` (standard template) or `:SP:` (specific to this project).

**Dependencies.** Python packages: exact pins in `requirements.txt`. ROS packages: `package.xml`, installed with rosdep. `pyproject.toml` holds tool settings only.

## Tests

- Every change to the IDS, controller or planner logic comes with a unit test. Keep the logic in the ROS-free libraries (`ids_core`, the tracking core, the friction model, the Python modules) so it can be tested without ROS or Gazebo.
- The real-time paths (`IdsPipeline::process`, `TrackingCore::update`) must not allocate memory: `test_realtime` and `UpdateNeverAllocates` check this.
- Python tests must pass on pytest 7.4.4 (Ubuntu 24.04 / Jazzy) and on current pytest. Do not name a helper `setup` at module level.

## Changing the IDS

- A new IDS setting needs: a field in `ids_core/config.hpp`, a line in the binding table of `ids_ros/src/parameters.cpp`, the new expected count in `test_parameters.cpp` (39 parameters in v1.2), and an entry in `docs/CONFIGURATION.md`. If it changes detection, add it to `configSignature` so the fingerprint changes.
- Any change that affects detection invalidates existing calibrations: recalibrate before comparing results.
- Changes to the estimator or detector maths (noise settings, MEWMA, slow-channel caps, friction observability) need an explicit decision before implementation, and a before-and-after measurement.

## Adding an experiment

Add a scenario or a family to `src/ids_bringup/config/campaign.yaml` (format in `docs/CONFIGURATION.md` §6). `test_campaign.py` checks that every scenario is valid for the MitM.

For a new attack:

1. Add the attack, its tests and its scenario. Do not change the detector.
2. Run it in simulation with seeds 1, 2 and 3, and score it with `ids_evaluation`.
3. Add one row to the "Attack results" table in the README with the real result, even if the attack was missed.
4. Add a line under `[Unreleased]` in the changelog.

## Reporting results

State the scope with every number: seeds, joints, attack, run length. Measure the false-alarm rate per hour over the campaign, not over a single run. Exclude runs that the supervisor flags as not nominal (torque saturation above 1 %).
