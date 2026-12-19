"""
test_params.py
What:  Tests the params.yaml loader and the C++ header generator.
Core:  none
Shell: pytest test functions
"""

import subprocess
from pathlib import Path

import pytest
import yaml

import testbed_params
from testbed_params import cpp_header

SAMPLE = """
common:
    robot:
        fixed:
            dof: 7
            home_rad: [0.0, 0.5]
demo_pkg:
    demo:
        tunable:
            rate_hz: 50.0
        fixed:
            port: 502
"""


@pytest.fixture
def sample_file(tmp_path, monkeypatch):
    """
    Purpose:    Points the loader at a small params file instead of the repository's.
    Input:      tmp_path, monkeypatch pytest fixtures.
    Output:     pathlib.Path of the written file.
    Complexity: O(1).
    Hazards:    Clears the loader's file cache so other tests are not affected.
    """
    path = tmp_path / "params.yaml"
    path.write_text(SAMPLE)
    monkeypatch.setenv(testbed_params.ENV_VAR, str(path))
    testbed_params.read_params.cache_clear()
    yield path
    testbed_params.read_params.cache_clear()


def test_load_merges_sections_and_freezes_lists(sample_file):
    """Purpose: a block reads as one flat, read-only set of names."""
    demo = testbed_params.load("demo_pkg", "demo")
    # NEGATIVE SPACE
    assert demo.rate_hz == 50.0 and isinstance(demo.rate_hz, float)
    # NEGATIVE SPACE
    assert demo.port == 502 and isinstance(demo.port, int)
    robot = testbed_params.load("common", "robot")
    # NEGATIVE SPACE
    assert robot.home_rad == (0.0, 0.5)


def test_load_rejects_unknown_block(sample_file):
    """Purpose: a typo in a block path fails loudly at import time."""
    with pytest.raises(KeyError):
        testbed_params.load("demo_pkg", "missing")


def test_merge_rejects_a_name_in_both_sections():
    """Purpose: one name cannot be both tunable and fixed."""
    with pytest.raises(ValueError):
        testbed_params.merge_sections({"tunable": {"a": 1}, "fixed": {"a": 2}}, "x")


def test_merge_rejects_unknown_sections():
    """Purpose: only tunable and fixed are allowed inside a block."""
    with pytest.raises(ValueError):
        testbed_params.merge_sections({"other": {"a": 1}}, "x")


def test_repository_file_loads():
    """Purpose: the real params.yaml parses and every block has valid sections."""
    path = Path(__file__).resolve().parents[3] / "params.yaml"
    tree = yaml.safe_load(path.read_text())
    for top, blocks in tree.items():
        for name, block in blocks.items():
            testbed_params.merge_sections(block, f"{top}.{name}")


def test_cpp_literals_keep_types_and_values():
    """Purpose: C++ reads exactly the number Python reads, with the same type."""
    # NEGATIVE SPACE
    assert cpp_header.cpp_literal(7) == "7"
    # NEGATIVE SPACE
    assert cpp_header.cpp_literal(1e-9) == "1e-09"
    # NEGATIVE SPACE
    assert cpp_header.cpp_literal(100.0) == "100.0"
    # NEGATIVE SPACE
    assert cpp_header.cpp_value("v", [1.0, 2.5]) == (
        "inline constexpr std::array<double, 2> v = {1.0, 2.5};"
    )
    with pytest.raises(TypeError):
        cpp_header.cpp_literal(True)


def test_header_compiles(tmp_path):
    """Purpose: the generated header is valid C++ when a compiler is available."""
    tree = yaml.safe_load(SAMPLE)
    header = tmp_path / "demo_pkg" / "params.hpp"
    header.parent.mkdir()
    header.write_text(cpp_header.render_header(tree, "demo_pkg"))
    source = tmp_path / "check.cpp"
    source.write_text(
        '#include "demo_pkg/params.hpp"\n'
        "static_assert(testbed::robot::dof == 7);\n"
        "static_assert(demo_pkg::params::demo::port == 502);\n"
        "int main() { return 0; }\n"
    )
    compiler = subprocess.run(["which", "g++"], capture_output=True, text=True).stdout.strip()
    if not compiler:
        pytest.skip("no C++ compiler")
    result = subprocess.run(
        [compiler, "-std=c++20", "-fsyntax-only", "-I", str(tmp_path), str(source)],
        capture_output=True,
        text=True,
    )
    # NEGATIVE SPACE
    assert result.returncode == 0, result.stderr


def test_main_writes_the_header(tmp_path):
    """Purpose: the command CMake runs writes the header and reports usage errors."""
    params = tmp_path / "params.yaml"
    params.write_text(SAMPLE)
    out = tmp_path / "params.hpp"
    # NEGATIVE SPACE
    assert cpp_header.main([str(params), "demo_pkg", str(out)]) == 0
    # NEGATIVE SPACE
    assert "namespace demo_pkg::params::demo" in out.read_text()
    # NEGATIVE SPACE
    assert cpp_header.main([]) == cpp_header.USAGE_ERROR
