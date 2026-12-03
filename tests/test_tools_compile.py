"""Every script in tools/ compiles under the running Python (CI runs 3.10 and 3.12): the tools are not imported by
the other tests, so syntax only newer Pythons accept (quotes of the same kind nested in an f-string, 3.12+) went
unnoticed in tools/port_mesh.py on 2026-12-03."""
import py_compile
from pathlib import Path

import pytest

TOOLS = sorted((Path(__file__).resolve().parents[1] / "tools").glob("*.py"))


@pytest.mark.parametrize("path", TOOLS, ids=lambda p: p.name)
def test_tool_compiles(path, tmp_path):
    py_compile.compile(str(path), cfile=str(tmp_path / (path.stem + ".pyc")), doraise=True)
