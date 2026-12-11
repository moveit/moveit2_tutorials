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
        "pose_tracking_tutorial.launch.py",
    )
    tutorial_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_path),
        launch_arguments={"launch_rviz": "false"}.items(),
    )
    keep_alive = TimerAction(
        period=120.0,
        actions=[LogInfo(msg="Test keep-alive timeout reached")],
    )
    return launch.LaunchDescription(
        [
            tutorial_launch,
            keep_alive,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestPoseTrackingTutorial(unittest.TestCase):
    def test_tutorial_completes(self, proc_info):
        proc_info.assertWaitForShutdown(process="pose_tracking_tutorial", timeout=90.0)


@launch_testing.post_shutdown_test()
class TestPoseTrackingPostShutdown(unittest.TestCase):
    def test_exit_code_and_output(self, proc_info, proc_output):
        launch_testing.asserts.assertExitCodes(
            proc_info, process="pose_tracking_tutorial"
        )
        launch_testing.asserts.assertInStderr(
            proc_output,
            "Switched to command input type: Pose",
            process="pose_tracking_tutorial",
        )
