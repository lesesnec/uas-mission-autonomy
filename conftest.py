"""Requirement-tagged tests and verification evidence export.

Tag a test with ``@pytest.mark.req("SYS-MP-001")`` and record measured values
with the ``measure`` fixture. ``pytest --evidence verification/results.json``
writes a file that sar-uas-mbse/tools/trace.py reads to close the
requirement -> verification loop.
"""
from __future__ import annotations

import datetime as dt
import json
import os
import subprocess
from pathlib import Path

import pytest

REPO = "uas-mission-autonomy"
_results: dict[str, dict] = {}


def pytest_addoption(parser):
    parser.addoption("--evidence", default=None, help="write requirement verification results JSON here")


def pytest_configure(config):
    config.addinivalue_line("markers", "req(*ids): system requirement(s) this test verifies")


@pytest.fixture
def measure(request):
    """Record a measured value against the requirement(s) this test verifies."""
    store = _results.setdefault(request.node.nodeid, {}).setdefault("measured", {})

    def _record(name: str, value):
        store[name] = round(value, 4) if isinstance(value, float) else value

    return _record


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    rep = outcome.get_result()
    marker_ids = [i for m in item.iter_markers("req") for i in m.args]
    if not marker_ids:
        return
    rec = _results.setdefault(item.nodeid, {})
    rec["requirements"] = sorted(set(marker_ids))
    if rep.when == "call" or (rep.when == "setup" and rep.outcome != "passed"):
        rec["outcome"] = rep.outcome


def _commit() -> str:
    if os.environ.get("GITHUB_SHA"):
        return os.environ["GITHUB_SHA"][:12]
    try:
        return subprocess.check_output(["git", "rev-parse", "--short=12", "HEAD"], text=True,
                                       stderr=subprocess.DEVNULL).strip()
    except Exception:
        return "uncommitted"


def pytest_sessionfinish(session, exitstatus):
    path = session.config.getoption("--evidence")
    if not path:
        return
    results = [dict(nodeid=k, **v) for k, v in sorted(_results.items()) if "outcome" in v]
    doc = {
        "repo": REPO,
        "commit": _commit(),
        "generated": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
        "results": results,
    }
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(doc, indent=2) + "\n")
