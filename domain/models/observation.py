"""Canonical observation model.

For the first migration step we re-export the existing implementation so the
rest of the refactor can converge on one import path.
"""

from utils.observation import EgoStatus, ObjectStatus, Observation

__all__ = ["EgoStatus", "ObjectStatus", "Observation"]
