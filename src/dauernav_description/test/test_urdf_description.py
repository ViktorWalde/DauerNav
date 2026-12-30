"""Validates the Ackermann URDF/Xacro kinematic tree, inertias, limits, and sensors."""

from __future__ import annotations

import math
import pathlib
import subprocess
import tempfile
import xml.etree.ElementTree as ET


def _expand_xacro() -> tuple[str, ET.Element]:
    pkg_dir = pathlib.Path(__file__).resolve().parents[1]
    xacro_path = pkg_dir / "urdf" / "ackermann_vehicle.urdf.xacro"
    result = subprocess.run(
        ["xacro", str(xacro_path), "controllers_yaml:=/tmp/controllers.yaml"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, f"xacro failed:\n{result.stderr}"
    return result.stdout, ET.fromstring(result.stdout)


def test_xacro_expands_and_passes_check_urdf() -> None:
    urdf_xml, _ = _expand_xacro()
    with tempfile.NamedTemporaryFile(mode="w", suffix=".urdf", encoding="utf-8") as tmp:
        tmp.write(urdf_xml)
        tmp.flush()
        check = subprocess.run(
            ["check_urdf", tmp.name],
            capture_output=True,
            text=True,
            check=False,
        )
    assert check.returncode == 0, f"check_urdf failed:\n{check.stdout}\n{check.stderr}"


def test_rep105_frame_tree_and_ackermann_geometry() -> None:
    _, root = _expand_xacro()
    links = {link.attrib["name"]: link for link in root.findall("link")}
    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}

    expected_links = {
        "base_footprint",
        "base_link",
        "imu_link",
        "lidar_link",
        "front_left_steer_link",
        "front_right_steer_link",
        "front_left_wheel_link",
        "front_right_wheel_link",
        "rear_left_wheel_link",
        "rear_right_wheel_link",
    }
    assert expected_links.issubset(links.keys())

    # Validate Ackermann geometry matches dauernav_vehicle defaults (2.4 m x 1.6 m).
    fl_xyz = [float(v) for v in joints["front_left_steer_joint"].find("origin").attrib["xyz"].split()]
    fr_xyz = [float(v) for v in joints["front_right_steer_joint"].find("origin").attrib["xyz"].split()]
    rl_xyz = [float(v) for v in joints["rear_left_wheel_joint"].find("origin").attrib["xyz"].split()]
    rr_xyz = [float(v) for v in joints["rear_right_wheel_joint"].find("origin").attrib["xyz"].split()]

    assert math.isclose(fl_xyz[0] - rl_xyz[0], 2.4, rel_tol=1e-6)
    assert math.isclose(fr_xyz[0] - rr_xyz[0], 2.4, rel_tol=1e-6)
    assert math.isclose(fl_xyz[1] - fr_xyz[1], 1.6, rel_tol=1e-6)
    assert math.isclose(rl_xyz[1] - rr_xyz[1], 1.6, rel_tol=1e-6)

    for steer_joint_name in ("front_left_steer_joint", "front_right_steer_joint"):
        joint = joints[steer_joint_name]
        assert joint.attrib["type"] == "revolute"
        limit = joint.find("limit")
        assert limit is not None
        assert math.isclose(float(limit.attrib["lower"]), -0.55, rel_tol=1e-6)
        assert math.isclose(float(limit.attrib["upper"]), 0.55, rel_tol=1e-6)


def test_dynamic_links_have_coherent_positive_definite_inertias() -> None:
    _, root = _expand_xacro()
    for link in root.findall("link"):
        name = link.attrib["name"]
        if name == "base_footprint":
            continue
        inertial = link.find("inertial")
        assert inertial is not None, f"link {name} missing <inertial>"
        mass = float(inertial.find("mass").attrib["value"])
        assert mass > 0.0, f"link {name} must have positive mass"

        inertia = inertial.find("inertia")
        ixx = float(inertia.attrib["ixx"])
        iyy = float(inertia.attrib["iyy"])
        izz = float(inertia.attrib["izz"])
        assert ixx > 0.0 and iyy > 0.0 and izz > 0.0, f"link {name} non-positive inertia"
        assert ixx + iyy >= izz - 1e-9, f"link {name} violates triangle inequality (Izz)"
        assert ixx + izz >= iyy - 1e-9, f"link {name} violates triangle inequality (Iyy)"
        assert iyy + izz >= ixx - 1e-9, f"link {name} violates triangle inequality (Ixx)"


def test_noisy_sensors_and_ros2_control_interfaces_present() -> None:
    _, root = _expand_xacro()
    sensors = {s.attrib["type"]: s for s in root.findall(".//gazebo/sensor")}
    assert "imu" in sensors, "missing Gazebo IMU sensor"
    assert "gpu_lidar" in sensors, "missing Gazebo 2D GPU LiDAR sensor"
    assert sensors["imu"].find(".//noise[@type='gaussian']") is not None
    assert sensors["gpu_lidar"].find(".//noise/type").text == "gaussian"

    r2c = root.find("ros2_control")
    assert r2c is not None
    r2c_joints = {j.attrib["name"] for j in r2c.findall("joint")}
    for required in (
        "rear_left_wheel_joint",
        "rear_right_wheel_joint",
        "front_left_steer_joint",
        "front_right_steer_joint",
    ):
        assert required in r2c_joints
