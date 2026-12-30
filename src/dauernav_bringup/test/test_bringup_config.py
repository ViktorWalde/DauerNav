"""Validates M1 bringup YAML configs, Gazebo world SDF, launch syntax, and observability layouts."""

from __future__ import annotations

import json
import math
import pathlib
import py_compile
import subprocess
import xml.etree.ElementTree as ET

import yaml


PKG_DIR = pathlib.Path(__file__).resolve().parents[1]


def test_ackermann_controller_yaml_matches_vehicle_urdf() -> None:
    cfg = yaml.safe_load((PKG_DIR / "config" / "ackermann_controllers.yaml").read_text("utf-8"))
    cm_params = cfg["controller_manager"]["ros__parameters"]
    assert cm_params["joint_state_broadcaster"]["type"] == "joint_state_broadcaster/JointStateBroadcaster"
    assert (
        cm_params["ackermann_steering_controller"]["type"]
        == "ackermann_steering_controller/AckermannSteeringController"
    )

    ctrl = cfg["ackermann_steering_controller"]["ros__parameters"]
    # ROS 2 Jazzy steering_controllers_library expects [right, left] ordering.
    assert ctrl["traction_joints_names"] == ["rear_right_wheel_joint", "rear_left_wheel_joint"]
    assert ctrl["steering_joints_names"] == ["front_right_steer_joint", "front_left_steer_joint"]
    assert math.isclose(ctrl["wheelbase"], 2.4, rel_tol=1e-6)
    assert math.isclose(ctrl["traction_track_width"], 1.6, rel_tol=1e-6)
    assert math.isclose(ctrl["steering_track_width"], 1.6, rel_tol=1e-6)
    assert math.isclose(ctrl["traction_wheels_radius"], 0.35, rel_tol=1e-6)
    assert ctrl["odom_frame_id"] == "odom"
    assert ctrl["base_frame_id"] == "base_footprint"
    assert ctrl["open_loop"] is False

    # Cross-check joint names against the expanded dauernav_description URDF.
    desc_xacro = PKG_DIR.parent / "dauernav_description" / "urdf" / "ackermann_vehicle.urdf.xacro"
    result = subprocess.run(
        ["xacro", str(desc_xacro), "controllers_yaml:=/tmp/ctrl.yaml"],
        capture_output=True,
        text=True,
        check=True,
    )
    urdf_joints = {j.attrib["name"] for j in ET.fromstring(result.stdout).findall("joint")}
    for name in ctrl["traction_joints_names"] + ctrl["steering_joints_names"]:
        assert name in urdf_joints, f"Controller joint '{name}' missing from URDF"


def test_ros_gz_bridge_config_covers_m1_topics() -> None:
    entries = yaml.safe_load((PKG_DIR / "config" / "ros_gz_bridge.yaml").read_text("utf-8"))
    by_ros_topic = {entry["ros_topic_name"]: entry for entry in entries}
    expected = {
        "/clock": "rosgraph_msgs/msg/Clock",
        "/scan": "sensor_msgs/msg/LaserScan",
        "/imu/data": "sensor_msgs/msg/Imu",
        "/ground_truth/odom": "nav_msgs/msg/Odometry",
    }
    for topic, ros_type in expected.items():
        assert topic in by_ros_topic, f"Missing bridge entry for {topic}"
        assert by_ros_topic[topic]["ros_type_name"] == ros_type
        assert by_ros_topic[topic]["direction"] == "GZ_TO_ROS"


def test_yard_world_sdf_contains_required_gazebo_harmonic_systems() -> None:
    root = ET.parse(PKG_DIR / "worlds" / "dauernav_yard.sdf").getroot()
    world = root.find("world")
    assert world is not None and world.attrib["name"] == "dauernav_yard"

    plugin_names = {p.attrib["name"] for p in world.findall("plugin")}
    for required in (
        "gz::sim::systems::Physics",
        "gz::sim::systems::UserCommands",
        "gz::sim::systems::SceneBroadcaster",
        "gz::sim::systems::Sensors",
        "gz::sim::systems::Imu",
    ):
        assert required in plugin_names, f"Missing Gazebo Harmonic world plugin {required}"

    models = {m.attrib["name"] for m in world.findall("model")}
    assert {"ground_plane", "perimeter_walls", "warehouse_partitions", "yard_obstacles"}.issubset(
        models
    )


def test_observability_layouts_parse_and_compare_gt_vs_wheel_odom() -> None:
    foxglove_raw = (PKG_DIR / "config" / "foxglove_m1_layout.json").read_text("utf-8")
    foxglove = json.loads(foxglove_raw)
    assert "configById" in foxglove and "layout" in foxglove
    for topic in ("/ground_truth/odom", "/wheel_odom", "/scan", "/imu/data"):
        assert topic in foxglove_raw, f"Foxglove layout missing {topic}"

    pj_path = PKG_DIR / "config" / "plotjuggler_m1_layout.xml"
    pj_root = ET.parse(pj_path).getroot()
    assert pj_root.tag == "root"
    pj_text = pj_path.read_text("utf-8")
    assert "/ground_truth/odom/pose/pose/position/x" in pj_text
    assert "/wheel_odom/pose/pose/position/x" in pj_text


def test_launch_files_compile_cleanly() -> None:
    for launch_file in sorted((PKG_DIR / "launch").glob("*.launch.py")):
        py_compile.compile(str(launch_file), doraise=True)
