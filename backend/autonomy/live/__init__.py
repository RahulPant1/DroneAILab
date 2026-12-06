"""Missions in the live Fly view: a course (obstacles + waypoints) in the 3D world, and a mission autopilot.

The package: core.py = MissionSim; the mixins hold its topics; consts.py its numbers.
"""

from .consts import *  # noqa: F401,F403  (RETRY_AFTER_S, TRAIL_LOCKED, ... as before)
from .core import MissionSim  # noqa: F401
