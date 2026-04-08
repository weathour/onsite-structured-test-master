"""Repository-level startup checks."""

from pathlib import Path


def assert_runtime_layout() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    required_paths = [
        repo_root / "demo" / "start_main.py",
        repo_root / "planner" / "IDM" / "idm.py",
        repo_root / "utils" / "observation.py",
    ]
    missing = [str(path) for path in required_paths if not path.exists()]
    if missing:
        raise FileNotFoundError(
            "Runtime layout is incomplete. Missing required files: "
            + ", ".join(missing)
        )
