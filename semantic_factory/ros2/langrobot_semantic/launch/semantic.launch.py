"""Launch the semantic layer: association node, map recorder, and one detector per robot id. Never run; see README.md.

Every REQUIRED-but-unknown parameter in config/semantic.yaml is an empty string; the nodes refuse to start while one is empty,
so this launch cannot silently run with a guessed pose, topic, frame or intrinsics.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def _detectors(context):
    cfg = os.path.join(get_package_share_directory("langrobot_semantic"), "config", "semantic.yaml")
    robots = [r.strip() for r in LaunchConfiguration("robots").perform(context).split(",") if r.strip()]
    return [Node(package="langrobot_semantic", executable="detector_node", name="detector_node", namespace=r,
                 parameters=[cfg, {"robot": r}]) for r in robots]


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("langrobot_semantic"), "config", "semantic.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("semantic_factory_dir", description="absolute path of semantic_factory/ (provides semantic_pipeline)"),
        DeclareLaunchArgument("robots", description="comma separated robot ids (INTERFACE.md item 1)"),
        SetEnvironmentVariable("PYTHONPATH", [LaunchConfiguration("semantic_factory_dir"), ":", EnvironmentVariable("PYTHONPATH", default_value="")]),
        Node(package="langrobot_semantic", executable="association_node", name="association_node", parameters=[cfg]),
        Node(package="langrobot_semantic", executable="map_recorder_node", name="map_recorder_node", parameters=[cfg]),
        OpaqueFunction(function=_detectors),
    ])
