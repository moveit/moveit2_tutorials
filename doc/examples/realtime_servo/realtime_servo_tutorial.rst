Realtime Servo
===============

MoveIt Servo facilitates realtime control of your robot arm.


.. raw:: html

    <div style="position: relative; padding-bottom: 5%; height: 0; overflow: hidden; max-width: 100%; height: auto;">
        <iframe width="700px" height="400px" src="https://www.youtube.com/embed/j45Lagelpwo" frameborder="0" allow="autoplay; encrypted-media" allowfullscreen></iframe>
    </div>

MoveIt Servo accepts any of the following types of commands:

    1. Individual joint velocities.
    2. The desired velocity of end effector.
    3. The desired pose of end effector.

This enables teleoperation via a wide range of input schemes, or for other autonomous software to control the robot - in visual servoing or closed loop position control for instance.

Getting Started
---------------

If you haven't already done so, make sure you've completed the steps in :doc:`Getting Started </doc/tutorials/getting_started/getting_started>`.


Design overview
---------------

MoveIt Servo consists of two main parts: The core implementation ``Servo`` which provides a C++ interface, and the ``ServoNode`` which
wraps the C++ interface and provides a ROS interface. The configuration of Servo is done through ROS parameters specified in :moveit_codedir:`servo_parameters.yaml <moveit_ros/moveit_servo/config/servo_parameters.yaml>`.

In addition to the servoing capability, MoveIt Servo has some convenient features such as:

    - Checking for singularities
    - Checking for collisions
    - Motion smoothing
    - Joint position and velocity limits enforced

Singularity checking and collision checking are safety features that scale down the velocities when approaching singularities or collisions (self collision or collision with other objects).
The collision checking and smoothing are optional features that can be disabled using the ``check_collisions`` parameter and the ``use_smoothing`` parameters respectively.

The inverse kinematics is handled through either the inverse Jacobian or the robot's IK solver if one was provided.

If your robot has subgroups (for example, a dual-arm setup), you can switch which subgroup
Servo actuates at runtime using the ``active_subgroup`` parameter.


Inverse Kinematics in Servo
^^^^^^^^^^^^^^^^^^^^^^^^^^^

Inverse Kinematics may be handled internally by MoveIt Servo via inverse Jacobian calculations. However, you may also use an IK plugin.
To configure an IK plugin for use in MoveIt Servo, your robot config package must define one in a :code:`kinematics.yaml` file, such as the one
in the :moveit_resources_codedir:`Panda config package <panda_moveit_config/config/kinematics.yaml>`.
Several IK plugins are available :moveit_codedir:`within MoveIt <moveit_kinematics>`, as well as `externally <https://github.com/PickNikRobotics/bio_ik/tree/ros2>`_.
:code:`bio_ik/BioIKKinematicsPlugin` is the most common choice.

Once your :code:`kinematics.yaml` file has been populated, include it with the ROS parameters passed to the servo node in your launch file:

.. code-block:: python

    moveit_config = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .robot_description(file_path="config/panda.urdf.xacro")
        .to_moveit_configs()
    )
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        parameters=[
            servo_params,
            low_pass_filter_coeff,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics, # here is where kinematics plugin parameters are passed
        ],
    )


The above excerpt is taken from :moveit_codedir:`demo_ros_api.launch.py <moveit_ros/moveit_servo/launch/demo_ros_api.launch.py>` in MoveIt.
In the above example, the :code:`kinematics.yaml` file is taken from the :moveit_resources_codedir:`moveit_resources </>` repository in the workspace, specifically :code:`moveit_resources/panda_moveit_config/config/kinematics.yaml`.
The actual ROS parameter names that get passed by loading the yaml file are of the form :code:`robot_description_kinematics.<group_name>.<param_name>`, e.g. :code:`robot_description_kinematics.panda_arm.kinematics_solver`.

Since :code:`moveit_servo` does not allow undeclared parameters found in the :code:`kinematics.yaml` file to be set on the Servo node, custom solver parameters need to be declared from inside your plugin code.

For example, :code:`bio_ik` defines a :code:`getROSParam()` function in `bio_ik/src/kinematics_plugin.cpp <https://github.com/PickNikRobotics/bio_ik/blob/ros2/src/kinematics_plugin.cpp#L160>`_ that declares parameters if they're not found on the Servo Node.


Thread Priority
-----------------

For best performance when controlling hardware you want the main servo loop to have as little jitter as possible. The normal linux kernel is optimized for computational throughput and therefore is not well suited for hardware control. The two easiest kernel options are the `Real-time Ubuntu 22.04 LTS Beta <https://ubuntu.com/blog/real-time-ubuntu-released>`_ or `linux-image-rt-amd64 <https://packages.debian.org/bullseye/linux-image-rt-amd64>`_ on Debian Bullseye.

If you have a realtime kernel installed, the main thread of ``ServoNode`` automatically attempts to configure ``SCHED_FIFO`` with a priority of ``40``. See more documentation at :moveit_codedir:`config/servo_parameters.yaml <moveit_ros/moveit_servo/config/servo_parameters.yaml>`.


Setup on a New Robot
--------------------

The bare minimum requirements for running MoveIt Servo with your robot include:
    1. A valid URDF and SRDF of the robot.
    2. A controller that can accept joint positions or velocities.
    3. Joint encoders that provide rapid and accurate joint position feedback.

Because the kinematics are handled by the core parts of MoveIt, it is recommended that you have a valid config package for your robot and you can run the demo launch file included with it.


Using the C++ API
------------------
This can be beneficial when there is a performance requirement to avoid the overhead of ROS communication infrastructure, or when the output generated by Servo needs to be fed into some other controller that does not have a ROS interface.

When using MoveIt Servo with the C++ interface the three input command types are ``JointJogCommand``, ``TwistCommand`` and ``PoseCommand``.
The output from Servo when using the C++ interface is ``KinematicState``, a struct containing joint names, positions, velocities and accelerations.
As given by the definitions in :moveit_codedir:`datatypes <moveit_ros/moveit_servo/include/moveit_servo/utils/datatypes.hpp>` header file.

The first step is to create a ``Servo`` instance.

.. code-block:: c++

    // Import the Servo headers.
    #include <algorithm>
    #include <chrono>
    #include <moveit_servo/servo.hpp>
    #include <moveit_servo/utils/common.hpp>
    #include <trajectory_msgs/msg/joint_trajectory.hpp>

    // The node to be used by Servo.
    rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("servo_tutorial");

    // Get the Servo parameters.
    const std::string param_namespace = "moveit_servo";
    const std::shared_ptr<const servo::ParamListener> servo_param_listener =
        std::make_shared<const servo::ParamListener>(node, param_namespace);
    const servo::Params servo_params = servo_param_listener->get_params();

    // Create the planning scene monitor.
    const planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor =
        createPlanningSceneMonitor(node, servo_params);

    // Create a Servo instance.
    Servo servo = Servo(node, servo_param_listener, planning_scene_monitor);

    // Create a publisher for sending trajectory commands to the robot controller.
    auto trajectory_publisher = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
        servo_params.command_out_topic, rclcpp::SystemDefaultsQoS());

    // Get the current robot state. This is needed by getNextJointState().
    auto robot_state = planning_scene_monitor->getStateMonitor()->getCurrentState();
    const moveit::core::JointModelGroup* joint_model_group =
        robot_state->getJointModelGroup(servo_params.move_group_name);

Once you have a ``Servo`` instance and a ``robot_state``, you can send commands.
Each command type is shown below.

Using the JointJogCommand
"""""""""""""""""""""""""

.. code-block:: c++

    using namespace moveit_servo;

    // Create the command.
    JointJogCommand command;
    command.names = {"panda_joint7"};
    command.velocities = {0.4};

    // Set JointJogCommand as the input type.
    servo.setCommandType(CommandType::JOINT_JOG);

    // Get the joint states required to follow the command.
    // This is generally run in a loop.
    KinematicState next_joint_state = servo.getNextJointState(robot_state, command);

Using the TwistCommand
""""""""""""""""""""""

.. code-block:: c++

    using namespace moveit_servo;

    // Create the command: frame_id and {linear_x, linear_y, linear_z, angular_x, angular_y, angular_z}.
    TwistCommand command{"panda_link0", {0.0, 0.0, 0.05, 0.0, 0.0, 0.4}};

    // Set the command type.
    servo.setCommandType(CommandType::TWIST);

    // Get the joint states required to follow the command.
    // This is generally run in a loop.
    KinematicState next_joint_state = servo.getNextJointState(robot_state, command);

Using the PoseCommand
"""""""""""""""""""""

.. code-block:: c++

    using namespace moveit_servo;

    // Create the command.
    Eigen::Isometry3d ee_pose = Eigen::Isometry3d::Identity(); // This is a dummy pose.
    PoseCommand command{"panda_link0", ee_pose};

    // Set the command type.
    servo.setCommandType(CommandType::POSE);

    // Get the joint states required to follow the command.
    // This is generally run in a loop.
    KinematicState next_joint_state = servo.getNextJointState(robot_state, command);

Publishing the Output
"""""""""""""""""""""

The ``next_joint_state`` result must be published to the robot controller. Servo provides
utility functions for composing trajectory messages and maintaining a sliding window of
recent states:

.. code-block:: c++

    using namespace moveit_servo;

    std::deque<KinematicState> joint_cmd_rolling_window;
    bool needs_state_resync = false;
    // Maximum acceptable age of /joint_states feedback (adjust to your joint-state publish period).
    const auto max_state_age = rclcpp::Duration::from_seconds(0.1);
    const auto& group_joints = joint_model_group->getActiveJointModelNames();
    auto is_group_state_fresh = [&]() {
      std::vector<std::string> missing_joints;
      planning_scene_monitor->getStateMonitor()->haveCompleteState(max_state_age, missing_joints);
      return std::none_of(group_joints.begin(), group_joints.end(),
                          [&missing_joints](const std::string& joint_name) {
                            return std::find(missing_joints.begin(), missing_joints.end(), joint_name) !=
                                   missing_joints.end();
                          });
    };
    auto sync_state_and_window = [&](KinematicState& state, const rclcpp::Time& stamp) {
      robot_state->setJointGroupPositions(joint_model_group, state.positions);
      robot_state->setJointGroupVelocities(joint_model_group, state.velocities);
      servo.resetSmoothing(state);
      joint_cmd_rolling_window.clear();
      updateSlidingWindow(state, joint_cmd_rolling_window,
                          servo_params.max_expected_latency, stamp);
    };
    auto publish_hold_trajectory = [&](const KinematicState& state, const rclcpp::Time& stamp) {
      trajectory_msgs::msg::JointTrajectory hold_msg;
      hold_msg.header.stamp = stamp;
      hold_msg.joint_names = state.joint_names;
      trajectory_msgs::msg::JointTrajectoryPoint hold_point;
      const auto num_joints = static_cast<size_t>(state.positions.size());
      if (servo_params.publish_joint_positions)
      {
        hold_point.positions.assign(state.positions.data(),
                                    state.positions.data() + state.positions.size());
      }
      if (servo_params.publish_joint_velocities)
      {
        hold_point.velocities.assign(num_joints, 0.0);
      }
      if (servo_params.publish_joint_accelerations)
      {
        hold_point.accelerations.assign(num_joints, 0.0);
      }
      hold_point.time_from_start = rclcpp::Duration::from_seconds(servo_params.publish_period);
      hold_msg.points.push_back(hold_point);
      trajectory_publisher->publish(hold_msg);
    };

    // Wait for fresh feedback for all active joints in move_group_name before starting.
    while (rclcpp::ok() && !is_group_state_fresh())
    {
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
    if (!rclcpp::ok())
    {
      return;
    }
    const rclcpp::Time init_time = node->now();
    KinematicState current_state = servo.getCurrentRobotState(false);
    sync_state_and_window(current_state, init_time);

    // In your control loop (using the command from one of the sections above):
    if (!is_group_state_fresh())
    {
      if (!needs_state_resync)
      {
        joint_cmd_rolling_window.clear();
        needs_state_resync = true;
        RCLCPP_ERROR(node->get_logger(),
                     "Joint-state feedback is stale; "
                     "stopping motion and cancel the active trajectory via your controller interface.");
      }
    }
    else
    {
      if (needs_state_resync)
      {
        const rclcpp::Time now = node->now();
        KinematicState resync_state = servo.getCurrentRobotState(false);
        sync_state_and_window(resync_state, now);
        needs_state_resync = false;
      }

      KinematicState next_joint_state = servo.getNextJointState(robot_state, command);
      StatusCode status = servo.getStatus();

      if (status == StatusCode::HALT_FOR_COLLISION || status == StatusCode::INVALID)
      {
        // Do not add the zero-initialized next_joint_state to the rolling window.
        joint_cmd_rolling_window.clear();
        if (!is_group_state_fresh())
        {
          needs_state_resync = true;
          RCLCPP_ERROR(node->get_logger(),
                       "Joint-state feedback is stale during halt/rejected command; "
                       "cancel the active trajectory via your controller interface.");
        }
        else
        {
          const rclcpp::Time now = node->now();
          KinematicState reset_state = servo.getCurrentRobotState(false);

          // Command the controller to hold at the current measured positions with zero velocity,
          // overriding any previously published trajectory still executing, and reset state/smoother.
          publish_hold_trajectory(reset_state, now);
          sync_state_and_window(reset_state, now);
        }
      }
      else
      {
        updateSlidingWindow(next_joint_state, joint_cmd_rolling_window,
                            servo_params.max_expected_latency, node->now());
        if (const auto msg = composeTrajectoryMessage(servo_params, joint_cmd_rolling_window))
        {
          trajectory_publisher->publish(msg.value());
        }
        // Update the robot state for the next iteration.
        if (!joint_cmd_rolling_window.empty())
        {
          robot_state->setJointGroupPositions(joint_model_group,
                                              joint_cmd_rolling_window.back().positions);
          robot_state->setJointGroupVelocities(joint_model_group,
                                               joint_cmd_rolling_window.back().velocities);
        }
      }
    }

The status of MoveIt Servo resulting from the last command can be obtained by:

.. code-block:: c++

    StatusCode status = servo.getStatus();
    std::string status_msg = servo.getStatusMessage();

Use the status for higher-level decision making — for example, to stop sending commands
when the arm reaches a singularity or collision.

See :moveit_codedir:`moveit_servo/demos <moveit_ros/moveit_servo/demos/cpp_interface>` for complete examples of using the C++ interface.
The demos can be launched using the launch files found in :moveit_codedir:`moveit_servo/launch <moveit_ros/moveit_servo/launch>`.

.. code-block:: bash

    ros2 launch moveit_servo demo_joint_jog.launch.py
    ros2 launch moveit_servo demo_twist.launch.py
    ros2 launch moveit_servo demo_pose.launch.py


Using the ROS API
-----------------

To use MoveIt Servo through the ROS interface, it must be launched as a ``Node`` or ``Component`` along with the required parameters as seen :moveit_codedir:`here <moveit_ros/moveit_servo/launch/demo_ros_api.launch.py>`.

When using MoveIt Servo with the ROS interface the commands are ROS messages of the following types published to respective topics specified by the Servo parameters.

    1. ``control_msgs::msg::JointJog`` on the topic specified by the ``joint_command_in_topic`` parameter.
    2. ``geometry_msgs::msg::TwistStamped`` on the topic specified by the ``cartesian_command_in_topic`` parameter.
    3. ``geometry_msgs::msg::PoseStamped`` on the topic specified by the ``pose_command_in_topic`` parameter.

Twist and Pose commands require that the ``header.frame_id`` is always specified.
The output from ``ServoNode`` (the ROS interface) can either be ``trajectory_msgs::msg::JointTrajectory`` or ``std_msgs::msg::Float64MultiArray``
selected using the *command_out_type* parameter, and published on the topic specified by *command_out_topic* parameter.

The command type can be selected using the ``ServoCommandType`` service, see definition :moveit_msgs_codedir:`ServoCommandType <srv/ServoCommandType.srv>`.

From the CLI:

.. code-block:: bash

    ros2 service call /<node_name>/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"

Programmatically:

.. code-block:: c++

        switch_input_client = node->create_client<moveit_msgs::srv::ServoCommandType>("/<node_name>/switch_command_type");
        auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
        request->command_type = moveit_msgs::srv::ServoCommandType::Request::TWIST;
        if (switch_input_client->wait_for_service(std::chrono::seconds(1)))
        {
          auto result = switch_input_client->async_send_request(request);
          if (result.get()->success)
          {
            RCLCPP_INFO_STREAM(node->get_logger(), "Switched to input type: Twist");
          }
          else
          {
            RCLCPP_WARN_STREAM(node->get_logger(), "Could not switch input to: Twist");
          }
        }

Similarly, servoing can be paused using the pause service ``<node_name>/pause_servo`` of type ``std_msgs::srv::SetBool``.

When using the ROS interface, the status of Servo is available on the topic ``/<node_name>/status``, see definition :moveit_msgs_codedir:`ServoStatus <msg/ServoStatus.msg>`.

Launch ROS interface demo:

.. code-block:: bash

    ros2 launch moveit_servo demo_ros_api.launch.py

Once the demo is running, the robot can be teleoperated through the keyboard.

Launch the keyboard demo:

.. code-block:: bash

    ros2 run moveit_servo servo_keyboard_input

Using a SpaceMouse
^^^^^^^^^^^^^^^^^^

If you have a 3Dconnexion SpaceMouse, it registers on modern Linux kernels as a generic HID joystick, so you can send 6DoF Cartesian commands via ``joy`` and ``teleop_twist_joy`` without running ``spacenavd``. With the demo still running, in a new terminal, run:

.. code-block:: bash

    ros2 launch moveit2_tutorials servo_spacenav_input.launch.py

If your SpaceMouse model maps axes differently, inspect ``ros2 topic echo /joy`` and adjust :codedir:`spacemouse_teleop_twist_joy.yaml <examples/realtime_servo/config/spacemouse_teleop_twist_joy.yaml>`.

An example of using the pose commands in the context of servoing to open a door can be seen in this :codedir:`example <examples/realtime_servo/src/pose_tracking_tutorial.cpp>`.

.. code-block:: bash

    ros2 launch moveit2_tutorials pose_tracking_tutorial.launch.py

Signal Smoothing
----------------

Reviewing :moveit_codedir:`servo_parameters.yaml <moveit_ros/moveit_servo/config/servo_parameters.yaml>`, notice the parameter `smoothing_filter_plugin_name`. This helps smooth out any irregularities in joint commands to the robot, for example if there is an inconsistent period between commands. It can greatly reduce wear-and-tear on the robot's actuators and, in fact, many robots will not move unless incoming commands are sufficiently smooth. These are plugins so any user can write their own.

The current options are:

`online_signal_smoothing::ButterworthFilterPlugin`: This is a very simple low-pass filter, slightly more advanced than a moving average.

Benefits: computationally efficient, never overshoots the command in joint space.

Drawbacks: may deviate slightly from "straight line motion" in Cartesian space. Does not explicitly limit actuator jerk or acceleration.

`online_signal_smoothing::AccelerationLimitedPlugin`: This is an optimization-based algorithm that obeys the robot's acceleration limits (if feasible). Read more at https://github.com/moveit/moveit2/pull/2651

Benefits: Maintains the desired direction of motion as long as it's kinematically feasible to do so. Can be useful for "sharp corners." Ensures robot joint acceleration limits are not violated.

Drawbacks: Does not explicitly limit actuator jerk. Still can deviate from the intended direction of motion if the incoming command is not possible. May overshoot.

`online_signal_smoothing::RuckigFilterPlugin`: This uses the well-known `Ruckig library <https://github.com/pantor/ruckig>`_ to ensure robot motions always obey joint and acceleration limits. Read more at https://github.com/moveit/moveit2/pull/2956

Benefits: The smoothest option. Required for certain industrial robots.

Drawbacks: Sometimes deviates from the intended direction of motion. For example, tends to make a swirling motion at sharp corners. To prevent the swirling motion requires extra logic on the incoming commands, outside of MoveIt Servo. May overshoot.
