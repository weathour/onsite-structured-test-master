"""Planning orchestration service."""

from planning.idm.planner import LegacyIdmPlanner


class PlanningService:
    """Stable service boundary for the active planning stack."""

    def __init__(self) -> None:
        self._planner = LegacyIdmPlanner()

    def initialize(self, scenario_dict):
        return self._planner.initialize(scenario_dict)

    def plan(self, observation):
        return self._planner.plan(observation)

    @property
    def light(self):
        return self._planner.light
