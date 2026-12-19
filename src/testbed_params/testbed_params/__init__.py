"""
__init__.py
What:  Loads named blocks of numbers from the repository's params.yaml.
Core:  freeze, merge_sections, select_block
Shell: find_params_file, read_params, load
"""

import os
from collections import namedtuple
from functools import lru_cache
from pathlib import Path

import yaml

ENV_VAR = "TESTBED_PARAMS"
FILE_NAME = "params.yaml"
SECTIONS = ("tunable", "fixed")


def freeze(value):
    """
    Purpose:    Makes loaded values immutable, so a module cannot change a shared number by
                accident (a YAML list becomes a tuple, nested lists become nested tuples).
    Input:      value, any value produced by yaml.safe_load.
    Output:     The same value with every list turned into a tuple, recursively.
    Complexity: O(n) time and memory in the number of nested elements.
    Hazards:    Dicts are copied but stay mutable; params.yaml blocks hold only numbers and lists.
    """
    if isinstance(value, list):
        return tuple(freeze(v) for v in value)
    if isinstance(value, dict):
        return {k: freeze(v) for k, v in value.items()}
    return value


def merge_sections(block, where):
    """
    Purpose:    Joins a block's `tunable` and `fixed` sections into one flat set of names, so
                code reads PARAMS.name without caring which section a value lives in.
    Input:      block dict, one params.yaml block; where str, its key path for error messages.
    Output:     dict[str, value], every name in both sections.
    Complexity: O(n) time and memory in the number of names.
    Hazards:    ValueError if the block has keys other than tunable/fixed, or if one name is in
                both sections.
    """
    # CONTRACT
    if not isinstance(block, dict) or set(block) - set(SECTIONS):
        raise ValueError(f"params.yaml block {where} must hold only {SECTIONS}")
    merged = {}
    for section in SECTIONS:
        for name, value in (block.get(section) or {}).items():
            # NEGATIVE SPACE
            if name in merged:
                raise ValueError(f"params.yaml {where}: {name} is both tunable and fixed")
            merged[name] = freeze(value)
    return merged


def select_block(tree, keys):
    """
    Purpose:    Finds one block in the parsed params.yaml by its key path, such as
                ("ot_bridge", "modbus_map") or ("common", "robot").
    Input:      tree dict, the parsed file; keys tuple[str, ...], the path to the block.
    Output:     dict, the block found at that path.
    Complexity: O(len(keys)) time, O(1) memory.
    Hazards:    KeyError naming the missing path when a key does not exist.
    """
    node = tree
    for depth, key in enumerate(keys):
        if not isinstance(node, dict) or key not in node:
            raise KeyError(f"params.yaml has no block {'.'.join(keys[: depth + 1])}")
        node = node[key]
    return node


def find_params_file():
    """
    Purpose:    Locates params.yaml from any place the code runs: the repository, a colcon
                install tree, or a container where the file is mounted at /ws/params.yaml.
    Input:      None; reads the TESTBED_PARAMS environment variable and this file's location.
    Output:     pathlib.Path to params.yaml.
    Complexity: O(d) time in the directory depth, O(1) memory.
    Hazards:    FileNotFoundError when the variable is unset and no parent folder has the file.
    """
    override = os.environ.get(ENV_VAR)
    if override:
        return Path(override)
    here = Path(__file__)
    for start in (here.parent, here.resolve().parent):
        for folder in (start, *start.parents):
            candidate = folder / FILE_NAME
            if candidate.is_file():
                return candidate
    raise FileNotFoundError(f"{FILE_NAME} not found above {here}; set {ENV_VAR} to its path")


@lru_cache(maxsize=None)
def read_params(path):
    """
    Purpose:    Parses params.yaml once per process, however many modules load blocks from it.
    Input:      path str, the file to read.
    Output:     dict, the whole parsed file.
    Complexity: O(file size) time and memory on the first call, O(1) after that.
    Hazards:    yaml.YAMLError on a malformed file; later edits to the file are not seen by a
                running process.
    """
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def load(*keys):
    """
    Purpose:    Gives a module its numbers: PARAMS = load("ot_bridge", "modbus_map").
    Input:      keys str..., the key path of one block in params.yaml.
    Output:     A read-only namedtuple with one attribute per name in the block.
    Complexity: O(n) time and memory in the block's size.
    Hazards:    FileNotFoundError, KeyError or ValueError as described in the helpers; a typo
                in an attribute name raises AttributeError where it is used.
    """
    where = ".".join(keys)
    values = merge_sections(select_block(read_params(str(find_params_file())), keys), where)
    block_type = namedtuple("Params_" + "_".join(keys), values)
    return block_type(**values)
