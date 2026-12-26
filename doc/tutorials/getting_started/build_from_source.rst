Build MoveIt 2 from Source on Your Host Machine
==============================================

If you prefer to install ROS 2 and build MoveIt 2 from source directly on your host machine instead of using a :doc:`prebuilt Docker container </doc/tutorials/getting_started/getting_started>`, follow the steps below.
Building all the source code of MoveIt can take 20--30 minutes, depending on the CPU speed and available RAM of your computer.

Install ROS 2 and colcon
------------------------

.. include:: _supported_distros.rst

Choose one of the ROS 2 distributions above and follow its linked installation guide before continuing.

It is easy to miss steps when going through the ROS 2 installation tutorial.
If you run into errors in the next few steps, a good place to start is to go back and make sure you have installed ROS 2 correctly.
One that users commonly forget is to source the ROS 2 install itself.
Source the version of ROS 2 you installed (replace ``{DISTRO}`` with your installed distribution if different, such as ``jazzy`` or ``lyrical``):

.. code-block:: bash

  source /opt/ros/{DISTRO}/setup.bash

.. note:: Unlike ROS 1 setup scripts, in ROS 2 the setup scripts do not attempt to switch what version of ROS you are using.  This means that if you have previously sourced a different version of ROS, including from within your ``.bashrc`` file, you will run into errors during the building step.  To fix this change what is sourced in your ``.bashrc`` and start a new terminal.

Install `rosdep <http://wiki.ros.org/rosdep>`_ to install system dependencies : ::

  sudo apt install python3-rosdep

Once you have ROS 2 installed, make sure you have the most up to date packages: ::

  sudo rosdep init
  rosdep update
  sudo apt update
  sudo apt dist-upgrade

Install :ros_documentation:`Colcon <Tutorials/Colcon-Tutorial.html#install-colcon>` the ROS 2 build system with `mixin <https://github.com/colcon/colcon-mixin-repository>`_: ::

  sudo apt install python3-colcon-common-extensions
  sudo apt install python3-colcon-mixin
  colcon mixin add default https://raw.githubusercontent.com/colcon/colcon-mixin-repository/master/index.yaml
  colcon mixin update default

Install `vcstool <https://index.ros.org/d/python3-vcstool/>`_ : ::

  sudo apt install python3-vcstool

.. _create_colcon_workspace:

Create A Colcon Workspace and Download Tutorials
------------------------------------------------
For tutorials you will need to have a :ros_documentation:`colcon <Tutorials/Colcon-Tutorial.html#install-colcon>` workspace setup. ::

  mkdir -p ~/ws_moveit/src

Download Source Code of MoveIt and the Tutorials
------------------------------------------------
Move into your Colcon workspace and pull the MoveIt tutorials source, where ``<branch>`` can be ``main`` (for Jazzy, Lyrical, and Rolling) or ``humble`` (for ROS Humble; less maintained): ::

  cd ~/ws_moveit/src
  git clone -b <branch> https://github.com/moveit/moveit2_tutorials

Next we will download the source code for the rest of MoveIt: ::

  vcs import --recursive < moveit2_tutorials/moveit2_tutorials.repos

The import command may ask for your GitHub credentials.
You can just press Enter until it moves on (ignore the "Authentication failed" error).

.. note::

   If you are running inside a ``moveit/moveit2:<distro>-source`` container, ``/root/ws_moveit/src`` already contains ``moveit2``, ``moveit_msgs``, and ``moveit_resources``.
   Running ``vcs import`` without ``--skip-existing`` will report a non-empty directory error for those repositories (separate from any GitHub authentication prompt above).
   Pass ``--skip-existing`` to keep the pre-populated MoveIt sources intact, or build an overlay workspace using ``moveit2_tutorials/.github/upstream.repos`` as shown in :ref:`Use Your Own Code (Overlay Workspace) <doc/how_to_guides/how_to_setup_docker_containers_in_ubuntu:Use Your Own Code (Overlay Workspace)>`.

Build your Colcon Workspace
---------------------------
First remove all previously installed moveit binaries: ::

  sudo apt remove ros-$ROS_DISTRO-moveit*

The following will install from Debian any package dependencies not already in your workspace.
This is the step that will install MoveIt and all of its dependencies: ::

  sudo apt update && rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y

The next command will configure your Colcon workspace: ::

  cd ~/ws_moveit
  colcon build --mixin release


This build command will likely take a long time (20+ minutes) depending on your computer speed and amount of RAM available (we recommend 32 GB).

.. warning::
  Some of the packages built with this command require up to 16Gb of RAM to build. By default, ``colcon``  tries to build as many packages as possible at the same time.
  If you are low on computer memory, or if the build is generally having trouble completing on your computer,
  you can try appending ``--executor sequential`` to the ``colcon`` command above to build only one package at a time, or ``--parallel-workers <X>`` to limit the number of simultaneous builds. For even more limited machines, you can try running ``MAKEFLAGS="-j4 -l1" colcon build --executor sequential``.

If everything goes well, you should see the message "Summary: X packages finished" where X might be 50. If you have problems, try re-checking your :ref:`ROS Installation <doc/tutorials/getting_started/build_from_source:Install ROS 2 and colcon>`.

Setup Your Colcon Workspace
---------------------------

Source the Colcon workspace: ::

  source ~/ws_moveit/install/setup.bash

Optional: add the previous command to your ``.bashrc``: ::

   echo 'source ~/ws_moveit/install/setup.bash' >> ~/.bashrc

.. note:: Sourcing the ``setup.bash`` automatically in your ``~/.bashrc`` is
   not required and often skipped by advanced users who use more than one
   Colcon workspace at a time, but we recommend it for simplicity.

Next Step
---------
Nice job!
Return to :doc:`Getting Started </doc/tutorials/getting_started/getting_started>` to continue with the tutorials.
