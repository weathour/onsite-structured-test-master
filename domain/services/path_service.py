"""Path packaging service for runtime output."""


class PathService:
    """Normalizes planner path outputs for downstream publishers."""

    def prepare(self, global_path, local_path):
        return global_path, local_path
