import os
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
from launch.actions import IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts


def generate_test_description():
    launch_path = os.path.join(
        get_package_share_directory("moveit2_tutorials"),
        "launch",
        "robot_model_and_robot_state_tutorial.launch.py",
    )
    tutorial_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path)
    )
    # Keep launch alive until active tests complete and launch_testing shuts down.
    keep_alive = TimerAction(
        period=120.0,
        actions=[LogInfo(msg="Test keep-alive timeout reached")],
    )
    return launch.LaunchDescription(
        [
            TimerAction(period=0.5, actions=[tutorial_launch]),
            keep_alive,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestRobotModelAndRobotStateTutorial(unittest.TestCase):
    def test_tutorial_completes(self, proc_info):
        proc_info.assertWaitForShutdown(
            process="robot_model_and_robot_state_tutorial", timeout=60.0
        )


@launch_testing.post_shutdown_test()
class TestRobotModelAndRobotStatePostShutdown(unittest.TestCase):
    def test_exit_code_and_output(self, proc_info, proc_output):
        launch_testing.asserts.assertExitCodes(proc_info)
        launch_testing.asserts.assertInStderr(
            proc_output,
            "Model frame: world",
            process="robot_model_and_robot_state_tutorial",
        )
        launch_testing.asserts.assertInStderr(
            proc_output,
            "Current state is valid",
            process="robot_model_and_robot_state_tutorial",
        )
        launch_testing.asserts.assertInStderr(
            proc_output,
            "Jacobian:",
            process="robot_model_and_robot_state_tutorial",
        )
