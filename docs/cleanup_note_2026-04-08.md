# Cleanup Note 2026-04-08

## Scope

This cleanup pass removed clearly disposable environment artifacts and moved
historical leftovers into a dedicated archive folder without touching the
active real-car runtime path.

Archive root:

`D:\My_Research_data\programs\real-car\onsite-structured-test-master\.legacy_archive\2026-04-08-cleanup`

## Deleted

- `.idea/`
- `venv/`
- `.smoketest_logs/`
- `.manual_validation_logs/`
- all `__pycache__/`
- all `.pyc`
- all `.pyo`

## Moved To Archive

- `planner/IDM/idm (copy).py`
- `planner/IDM/global_path_12 (copy).py`
- `planner/IDM/test_01.py`
- `planner/IDM/test_02.py`
- `planner/IDM/test_03.py`
- `planner/IDM/test_04.py`
- `start.sh`
- `run_ubuntu.sh`
- `testPath-inside/`

## Reviewed And Kept

The following directories still belong to the original simulation/tooling
system and are still referenced by repository code or documentation:

- `OnSiteReplay/`
- `TessNG/`
- `scenario/`
- `assets/`
- `config/`

## Notes

- `TessNG/DLLs/Tessng.pyd` was restored after cleanup review because it is a
  real binary dependency, not a cache artifact.
- `.gitignore` was updated so cache/log artifacts stay out of the worktree on
  future runs.
