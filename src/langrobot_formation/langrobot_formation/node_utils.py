"""Small helpers shared by the ROS nodes (kept out of formation_core to keep that ROS-free)."""
import math
from dataclasses import fields

from .formation_core import FormationParams


def declare_formation_params(node) -> FormationParams:
    """Declare every FormationParams field as a ROS parameter (defaults from the dataclass)
    and return a FormationParams filled from the node's current values."""
    defaults = FormationParams()
    vals = {}
    for f in fields(FormationParams):
        node.declare_parameter(f.name, float(getattr(defaults, f.name)))
        vals[f.name] = float(node.get_parameter(f.name).value)
    return FormationParams(**vals)


def yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
