"""Compatibility wrapper for the historical start_main entrypoint."""

from app.runtime import run_realcar_runtime


def start_main():
    run_realcar_runtime()


if __name__ == "__main__":
    start_main()
