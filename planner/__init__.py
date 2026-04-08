"""Planner package.

Keep package import side effects minimal so utility modules can import planner
submodules without forcing the full IDM stack and its optional dependencies.
"""

PLANNER = None


def get_default_planner():
    from planner.IDM.idm import IDM

    return IDM
