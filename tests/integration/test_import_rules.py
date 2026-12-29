"""Enforces the module rules in docs/PROJECT_ARCHITECTURE.md, section 3."""

import ast
from pathlib import Path

import pytest

SOURCE = Path(__file__).parents[2] / "src" / "f22sim"
MODULES = {p.name for p in SOURCE.iterdir() if p.is_dir() and p.name != "__pycache__"}
PANDA_PACKAGES = {"panda3d", "direct"}
MAY_USE_PANDA = {"render", "ui", "app"}


def imported_names(code: str, package: str) -> set[str]:
    """All names a file imports, in full. `package` is where the file lives."""
    names = set()
    for node in ast.walk(ast.parse(code)):
        if isinstance(node, ast.Import):
            names.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom):
            origin = node.module or ""
            if node.level:
                parents = package.split(".")
                parents = parents[: len(parents) - node.level + 1]
                origin = ".".join([*parents, *filter(None, [origin])])
            names.update(f"{origin}.{alias.name}" for alias in node.names)
    return names


def broken_rules(module: str, code: str, package: str | None = None) -> list[str]:
    problems = []
    for name in sorted(imported_names(code, package or f"f22sim.{module}")):
        parts = name.split(".")
        if parts[0] in PANDA_PACKAGES and module not in MAY_USE_PANDA:
            problems.append(f"{module} may not use Panda3D ({name})")
        if parts[0] == "f22sim" and module != "app":
            target = parts[1] if len(parts) > 1 else "the whole project"
            allowed = {module} if module == "contracts" else {module, "contracts"}
            if target not in allowed:
                problems.append(f"{module} may not import {target} ({name})")
    return problems


@pytest.mark.parametrize("module", sorted(MODULES))
def test_module_follows_the_rules(module):
    files = list((SOURCE / module).rglob("*.py"))
    assert files
    problems = []
    for path in files:
        package = ".".join(["f22sim", *path.relative_to(SOURCE).parent.parts])
        problems += broken_rules(module, path.read_text(encoding="utf-8"), package)
    assert problems == []


def test_files_outside_the_modules_import_nothing_from_the_project_or_panda3d():
    for path in SOURCE.glob("*.py"):
        assert broken_rules("contracts", path.read_text(encoding="utf-8"), "f22sim") == []


def test_expected_modules_exist():
    assert MODULES == {
        "contracts", "config", "input", "flightcontrol", "physics", "render", "ui", "app",
    }  # fmt: skip


@pytest.mark.parametrize(
    ("module", "code"),
    [
        ("physics", "import panda3d.core"),
        ("physics", "from direct.showbase.ShowBase import ShowBase"),
        ("physics", "from f22sim.render import create_world_view"),
        ("physics", "from f22sim import render"),
        ("physics", "import f22sim"),
        ("physics", "from ..render import create_world_view"),
        ("physics", "def later():\n    import f22sim.ui"),
        ("contracts", "import f22sim.config"),
    ],
)
def test_the_checker_catches_forbidden_imports(module, code):
    assert broken_rules(module, code)


@pytest.mark.parametrize(
    ("module", "code"),
    [
        ("physics", "import numpy\nfrom f22sim.contracts import SimSnapshot"),
        ("physics", "from .stub import StubFlightModel"),
        ("render", "from panda3d.core import Vec3"),
        ("app", "from f22sim.physics import create_flight_model"),
    ],
)
def test_the_checker_accepts_allowed_imports(module, code):
    assert broken_rules(module, code) == []
