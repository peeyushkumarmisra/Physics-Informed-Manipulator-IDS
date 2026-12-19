"""
cpp_header.py
What:  Writes a C++ header of constexpr values from params.yaml for one package.
Core:  cpp_literal, cpp_value, render_block, render_header
Shell: main
"""

import sys

import yaml

COMMON = "common"
SECTIONS = ("tunable", "fixed")
USAGE_ERROR = 2


def cpp_literal(value):
    """
    Purpose:    Spells one number so the compiler reads exactly the value Python reads.
    Input:      value int or float from params.yaml.
    Output:     str, a C++ literal (repr keeps every float bit).
    Complexity: O(1) time and memory.
    Hazards:    TypeError for booleans or strings, which params.yaml must not hold.
    """
    # CONTRACT
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"params.yaml value {value!r} is not a number")
    text = repr(value)
    if isinstance(value, float) and not any(c in text for c in ".en"):
        text += ".0"
    return text


def cpp_value(name, value):
    """
    Purpose:    Declares one value: a scalar, or a std::array for a list of numbers.
    Input:      name str; value int, float or list of them.
    Output:     str, one `inline constexpr` line.
    Complexity: O(n) time and memory in the list length.
    Hazards:    TypeError for nested lists, which C++ code does not use.
    """
    if isinstance(value, list):
        kind = "double" if any(isinstance(v, float) for v in value) else "int"
        items = ", ".join(cpp_literal(float(v) if kind == "double" else v) for v in value)
        return f"inline constexpr std::array<{kind}, {len(value)}> {name} = {{{items}}};"
    kind = "double" if isinstance(value, float) else "int"
    return f"inline constexpr {kind} {name} = {cpp_literal(value)};"


def render_block(namespace, block):
    """
    Purpose:    Turns one params.yaml block into one C++ namespace.
    Input:      namespace str, such as "ids_core::params::config"; block dict with sections.
    Output:     str, the namespace text.
    Complexity: O(n) time and memory in the block's size.
    Hazards:    Names must be valid C++ identifiers; YAML keys are written as they are.
    """
    lines = [f"namespace {namespace} {{"]
    for section in SECTIONS:
        for name, value in (block.get(section) or {}).items():
            lines.append(cpp_value(name, value))
    lines.append(f"}}  // namespace {namespace}")
    return "\n".join(lines)


def render_header(tree, package):
    """
    Purpose:    Builds the whole header: shared `common` blocks once per translation unit
                (macro guard), then the package's own blocks.
    Input:      tree dict, the parsed params.yaml; package str, the CMake project name.
    Output:     str, the header text.
    Complexity: O(n) time and memory in the file's size.
    Hazards:    A package with no block of its own still gets the common blocks.
    """
    parts = [
        "// params.hpp: generated from params.yaml at build time; edit params.yaml, not this file.",
        "#pragma once",
        "#include <array>",
        "#ifndef TESTBED_PARAMS_COMMON_",
        "#define TESTBED_PARAMS_COMMON_",
    ]
    for name, block in (tree.get(COMMON) or {}).items():
        parts.append(render_block(f"testbed::{name}", block))
    parts.append("#endif")
    for name, block in (tree.get(package) or {}).items():
        parts.append(render_block(f"{package}::params::{name}", block))
    return "\n".join(parts) + "\n"


def main(argv=None):
    """
    Purpose:    Command used by testbed_params.cmake at configure time.
    Input:      argv [params_yaml, package, output_header] or None for sys.argv.
    Output:     int exit code; writes the header file.
    Complexity: O(file size) time and memory.
    Hazards:    Returns the usage error code on wrong arguments; OSError if the output folder
                cannot be written.
    """
    args = sys.argv[1:] if argv is None else argv
    if len(args) != len(("params", "package", "output")):
        sys.stderr.write("usage: cpp_header.py PARAMS_YAML PACKAGE OUTPUT_HPP\n")
        return USAGE_ERROR
    params_path, package, output = args
    with open(params_path, encoding="utf-8") as f:
        tree = yaml.safe_load(f)
    text = render_header(tree, package)
    with open(output, "w", encoding="utf-8") as f:
        f.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
