"""Top-level bootstrap for the real-car runtime."""

from app.healthcheck import assert_runtime_layout
from app.runtime import run_realcar_runtime


def run() -> None:
    """Start the repository's active runtime."""
    assert_runtime_layout()
    run_realcar_runtime()
