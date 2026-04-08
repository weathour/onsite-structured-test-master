"""Planner facade for the active IDM implementation."""

from planner.IDM.idm import IDM


class LegacyIdmPlanner:
    """Adapter around the current IDM implementation.

    The goal is to make the rest of the repository depend on this facade,
    then progressively split planner/IDM/idm.py behind it.
    """

    def __init__(self) -> None:
        self._planner = IDM()

    def initialize(self, scenario_dict):
        return self._planner.init(scenario_dict)

    def plan(self, observation):
        return self._planner.act(observation)

    @property
    def light(self):
        return self._planner.light
