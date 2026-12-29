"""Pytest fixtures and CLI options for topographic_planner offline tools tests."""

from __future__ import annotations

import os
from pathlib import Path
import sys

import pytest

REPO_ROOT: Path = Path(__file__).resolve().parents[2]
TOOLS_DIR: Path = REPO_ROOT / "tools"

if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))


def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--test-cloud",
        action="store",
        default=None,
        help=(
            "Optional path to a real .e57 or .pcd scan for the end-to-end smoke "
            "test (alternatively set TOPOGRAPHIC_TEST_CLOUD)."
        ),
    )
    parser.addoption(
        "--bag-verifier",
        action="store",
        default=None,
        help=(
            "Optional path to the compiled C++ verify_grid_map_bag helper "
            "(alternatively set TOPOGRAPHIC_BAG_VERIFIER)."
        ),
    )


@pytest.fixture(scope="session")
def test_cloud_path(request: pytest.FixtureRequest) -> Path | None:
    """Returns optional real point cloud path from CLI or environment, if provided."""
    raw = request.config.getoption("--test-cloud") or os.environ.get(
        "TOPOGRAPHIC_TEST_CLOUD"
    )
    if not raw:
        return None
    path = Path(raw).expanduser()
    if not path.is_absolute():
        path = (REPO_ROOT / path).resolve()
    return path


@pytest.fixture(scope="session")
def bag_verifier_path(request: pytest.FixtureRequest) -> Path | None:
    """Locates the compiled C++ verify_grid_map_bag helper if available."""
    raw = request.config.getoption("--bag-verifier") or os.environ.get(
        "TOPOGRAPHIC_BAG_VERIFIER"
    )
    if raw:
        candidate = Path(raw).expanduser().resolve()
        return candidate if candidate.is_file() else None

    for rel in (
        Path("build/topographic_planner/verify_grid_map_bag"),
        Path("build/verify_grid_map_bag"),
    ):
        candidate = REPO_ROOT / rel
        if candidate.is_file():
            return candidate
    return None
