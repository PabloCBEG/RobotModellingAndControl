"""Browser end-to-end test of the 3D front end (needs node + playwright + chromium).

Skipped automatically when those are not installed. Run it explicitly with
``pytest tests/test_rmcsim_web.py -ra``. The script ``tests/web/e2e.mjs`` checks,
in a real WebGL page, that the three.js hierarchy equals the frames computed by
``rmc``, and drives the sliders, IK panel, program runner, debugger and challenges.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import threading
from pathlib import Path

import pytest

from rmcsim.server import create_server

WEB_TESTS = Path(__file__).parent / "web"


def _playwright_available() -> bool:
    node = shutil.which("node")
    if not node:
        return False
    probe = subprocess.run(
        [node, "-e", "require('playwright')"], cwd=WEB_TESTS, capture_output=True
    )
    return probe.returncode == 0


pytestmark = [
    pytest.mark.slow,
    pytest.mark.skipif(not _playwright_available(), reason="node + playwright not available"),
]


def test_front_end_end_to_end(tmp_path):
    server, _ = create_server("127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}"
        proc = subprocess.run(
            ["node", "e2e.mjs", url], cwd=WEB_TESTS, capture_output=True, text=True, timeout=240
        )
    finally:
        server.shutdown()
        server.server_close()
    lines = [ln for ln in proc.stdout.splitlines() if ln.startswith(("[", "{"))]
    assert lines, f"no result from e2e.mjs\n{proc.stdout}\n{proc.stderr}"
    data = json.loads(lines[-1])
    if isinstance(data, dict):
        pytest.fail(
            f"e2e aborted: {data.get('fatal')} | console errors: {data.get('errors')} | done: {data.get('results')}"
        )
    failed = [r for r in data if not r["ok"]]
    assert not failed, json.dumps(failed, indent=1)
    assert len(data) >= 15


def test_robot_builder_end_to_end(tmp_path):
    server, _ = create_server("127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}"
        proc = subprocess.run(
            ["node", "builder_e2e.mjs", url],
            cwd=WEB_TESTS,
            capture_output=True,
            text=True,
            timeout=300,
        )
    finally:
        server.shutdown()
        server.server_close()
    lines = [ln for ln in proc.stdout.splitlines() if ln.startswith(("[", "{"))]
    assert lines, f"no result from builder_e2e.mjs\n{proc.stdout}\n{proc.stderr}"
    data = json.loads(lines[-1])
    if isinstance(data, dict):
        pytest.fail(f"builder e2e aborted: {data.get('fatal')} | errors: {data.get('errors')}")
    failed = [r for r in data if not r["ok"]]
    assert not failed, json.dumps(failed, indent=1)
    assert len(data) >= 18
