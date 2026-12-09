"""Offline kinematic scene for block programs (no arm, no broker).

A scene holds a start pose, named joint-space waypoints and virtual range
planes::

    {"start_deg": [50, 30, 32, 59, 0, 0, 0],
     "waypoints_deg": {"pre": [53, 30, 32, 59, 0, 0, 0]},
     "planes": {"tof_down": {"toward": "down", "coordinate_mm": 400}}}

Moves reuse the real FK/IK, so a program that passes here exercises the
same planning code as on hardware.  There is no contact, brake, compliance
or dynamics model.
"""

from __future__ import annotations

import math

from robot_agent.agent import blocks
from robot_agent.agent import semantic
from robot_agent.arm import kinematics


class KinematicScene:
    def __init__(self, scene, limits=None):
        blocks.fields(scene, "start_deg", "waypoints_deg", "planes")
        self.limits = list(limits or kinematics.DEFAULT_LIMITS_DEG)
        self.q = self.checked(scene["start_deg"])
        self.waypoints = {n: self.checked(q) for n, q in scene["waypoints_deg"].items()}
        self.planes = {}
        for plane_name, plane in scene["planes"].items():
            blocks.fields(plane, "toward", "coordinate_mm")
            coordinate = plane["coordinate_mm"]
            if (not isinstance(plane["toward"], str)
                    or type(coordinate) not in (int, float) or not math.isfinite(coordinate)):
                raise ValueError("invalid simulated range plane")
            self.planes[plane_name] = {"toward": semantic.direction_key(plane["toward"]), "coordinate_mm": coordinate}

    def checked(self, q):
        if (not isinstance(q, list) or len(q) != 7
                or not all(type(v) in (float, int) and lo <= v <= hi for v, (lo, hi) in zip(q, self.limits))):
            raise ValueError("scene joints are out of limits or invalid")
        return [float(v) for v in q]

    @staticmethod
    def xyz(q):
        return kinematics.link7_xyz_mm(q)

    def vector(self, source, after=0):
        position = self.xyz(self.q)
        if "waypoint" in source:
            if source["waypoint"] not in self.waypoints:
                raise ValueError(f"scene has no waypoint {source['waypoint']!r}")
            goal = self.xyz(self.waypoints[source["waypoint"]])
            return tuple(b - a for a, b in zip(position, goal))
        plane = self.planes[source["range"]]
        axis, sign = semantic.DIRECTIONS[plane["toward"]]
        delta = [0.0] * 3
        delta[axis] = plane["coordinate_mm"] - position[axis]
        if delta[axis] * sign < 0:
            raise ValueError("simulated plane is not in front of the range ray")
        return tuple(delta)

    def move(self, intent, recheck=None):
        if intent.action == "translate":
            q = semantic.translate(self.q, self.limits, intent.delta_mm)
        elif intent.action == "turn":
            q = self.q.copy()
            q[0] += intent.turn_deg
        elif intent.action == "goto":
            if intent.name not in self.waypoints:
                raise ValueError(f"scene has no waypoint {intent.name!r}")
            q = self.waypoints[intent.name]
        else:
            raise ValueError(f"unsupported simulated motion: {intent.action}")
        if recheck is not None:
            recheck()
        self.q = self.checked(list(q))
        return 0
