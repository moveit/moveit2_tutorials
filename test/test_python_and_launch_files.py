import importlib.util
from pathlib import Path
import py_compile

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
import pytest


CORE_LAUNCH_FILES = [
    "robot_model_and_robot_state_tutorial.launch.py",
    "planning_scene_tutorial.launch.py",
    "demo.launch.py",
    "motion_planning_api_tutorial.launch.py",
    "motion_planning_pipeline_tutorial.launch.py",
    "move_group_interface_tutorial.launch.py",
    "moveit_cpp_tutorial.launch.py",
    "planning_scene_ros_api_tutorial.launch.py",
    "mtc_demo_minimal.launch.py",
    "mtc_demo.launch.py",
    "pick_place_demo.launch.py",
    "pose_tracking_tutorial.launch.py",
]


def test_installed_python_files_compile(tmp_path):
    share_dir = Path(get_package_share_directory("moveit2_tutorials"))
    prefix_dir = Path(get_package_prefix("moveit2_tutorials"))

    launch_files = sorted((share_dir / "launch").glob("*.launch.py"))
    script_files = sorted((prefix_dir / "lib" / "moveit2_tutorials").glob("*.py"))

    assert launch_files, "Expected installed *.launch.py files in share/launch"
    assert script_files, "Expected installed *.py tutorial scripts in lib/"

    for idx, py_file in enumerate(launch_files + script_files):
        cfile = tmp_path / f"{idx}_{py_file.name}.pyc"
        py_compile.compile(str(py_file), cfile=str(cfile), doraise=True)


@pytest.mark.parametrize("launch_filename", CORE_LAUNCH_FILES)
def test_core_launch_descriptions_instantiate(launch_filename):
    launch_path = (
        Path(get_package_share_directory("moveit2_tutorials"))
        / "launch"
        / launch_filename
    )
    assert launch_path.is_file(), f"Missing installed launch file: {launch_path}"

    spec = importlib.util.spec_from_file_location(launch_path.stem, launch_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    description = module.generate_launch_description()
    assert isinstance(description, LaunchDescription)
    assert description.entities
