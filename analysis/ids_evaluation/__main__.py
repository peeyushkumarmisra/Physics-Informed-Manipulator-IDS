"""
__main__.py
What:  Runs one evaluation command: python3 -m ids_evaluation <command> [options].
Core:  (none)
Shell: main
"""

import sys

from ids_evaluation import cli

COMMANDS = {
    "export_run": cli.export_main,
    "evaluate": cli.evaluate_main,
    "compare_baselines": cli.compare_main,
    "replay_run": cli.replay_main,
    "split_legacy": cli.legacy_main,
}


def main(argv=None):
    """
    Purpose:    Keeps the five evaluation commands that `ros2 run ids_evaluation` used to
                offer, now that the package lives in analysis/ outside the ROS workspace.
    Input:      argv list[str] or None, the command name then its options (None: sys.argv).
    Output:     int, the command's exit code (2 on an unknown or missing command).
    Complexity: O(1) time and memory, plus the command itself.
    Hazards:    Prints usage to stderr and returns 2 when the command name is unknown.
    """
    args = sys.argv[1:] if argv is None else list(argv)
    if not args or args[0] not in COMMANDS:
        names = ", ".join(COMMANDS)
        sys.stderr.write(
            f"usage: python3 -m ids_evaluation <command> [options]; commands: {names}\n"
        )
        return 2
    return COMMANDS[args[0]](args[1:])


if __name__ == "__main__":
    sys.exit(main())
