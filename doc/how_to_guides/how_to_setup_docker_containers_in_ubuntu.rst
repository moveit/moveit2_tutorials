How to Set Up MoveIt 2 Docker Containers in Ubuntu
===================================================
This guide walks you through running MoveIt 2 inside a Docker container using the official prebuilt Docker images hosted on `Docker Hub (moveit/moveit2) <https://hub.docker.com/r/moveit/moveit2/tags>`__.
Using a prebuilt image lets you get an isolated MoveIt 2 environment up and running in minutes without having to build MoveIt 2 or a custom Docker image yourself.

Learning Objectives
-------------------

- How to use ``docker compose`` with prebuilt ``moveit/moveit2`` Docker images to run MoveIt 2 and the tutorials

Requirements
------------

- A supported Ubuntu version (see :ref:`Supported Distributions <doc/tutorials/getting_started/getting_started:Supported Distributions>`)
- `Docker Installation for Ubuntu <https://docs.docker.com/engine/install/ubuntu/>`_
- `NVIDIA drivers for Docker <https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html#setting-up-nvidia-container-toolkit>`_ (optional, for GPU-accelerated rendering)
- `docker compose (if not already installed via Docker Desktop) <https://docs.docker.com/compose/install/>`_

Steps
-----
1. Install Docker and ``docker compose`` (links are available in the Requirements section) and be sure to follow the `Linux Post Install instructions <https://docs.docker.com/engine/install/linux-postinstall/#manage-docker-as-a-non-root-user>`_.
If you do not complete these additional steps you will need to preface all ``docker`` commands with ``sudo``.

2. Open a terminal session and download ``docker-compose.yml``:

  .. code-block:: bash

    wget https://raw.githubusercontent.com/moveit/moveit2_tutorials/{REPOS_FILE_BRANCH}/.docker/docker-compose.yml

3. Launch a container using one of the prebuilt ``moveit/moveit2`` images from `Docker Hub <https://hub.docker.com/r/moveit/moveit2/tags>`__ (you may need to hyphenate ``docker-compose`` if using compose V1):

   .. code-block:: bash

    DOCKER_IMAGE={REPOS_FILE_BRANCH}-{DISTRO}-tutorial-source docker compose run --rm --name moveit2_container gpu

   Docker will automatically pull the prebuilt image from Docker Hub. You can replace ``DOCKER_IMAGE`` with any tag from `moveit/moveit2 tags <https://hub.docker.com/r/moveit/moveit2/tags>`__, such as:

   - **Tutorial images** (MoveIt 2 + completed tutorials prebuilt): ``main-jazzy-tutorial-source``, ``main-rolling-tutorial-source``, or ``humble-humble-tutorial-source`` (following ``<branch>-<ros_distro>-tutorial-source``).
   - **Source images** (MoveIt 2 built from source, ready for your own workspace): ``lyrical-source``, ``jazzy-source``, or ``rolling-source``.
   - **Release images** (MoveIt 2 installed via Debian binaries): ``jazzy-release``, ``humble-release``, or ``rolling-release``.

   Similarly, you can replace the ``gpu`` service name with ``cpu`` if you do not wish to run using NVIDIA GPU drivers, and you can change the name of the container by replacing ``moveit2_container``.
   The ``--rm`` argument removes the container when you stop (or exit) it; omit ``--rm`` if you want to keep your modified container on disk and restart it later using ``docker start -ai moveit2_container``.

4. You should now be inside of your Docker container, in the workspace directory. If you used a ``-tutorial-source`` image, the completed :doc:`Planning Around Objects </doc/tutorials/planning_around_objects/planning_around_objects>` and :doc:`Pick and Place with MoveIt Task Constructor </doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor>` tutorials are already built and ready to run — go ahead and try one of the launch commands like ``ros2 launch moveit2_tutorials demo.launch.py``.

   The ``-source`` and ``-release`` images do not include the prebuilt tutorials. If you only want to run the tutorials, switch to a ``-tutorial-source`` image. Otherwise, to build ``moveit2_tutorials`` as an overlay workspace while keeping the container's MoveIt installation intact (the ``-release`` Debian binaries in ``/opt/ros/$ROS_DISTRO`` or the ``-source`` underlay in ``/root/ws_moveit/install``):

   .. code-block:: bash

       apt-get update && apt-get install -y ros-dev-tools
       mkdir -p ~/ws_tutorials/src && cd ~/ws_tutorials/src
       git clone -b {REPOS_FILE_BRANCH} https://github.com/moveit/moveit2_tutorials
       vcs import --skip-existing . < moveit2_tutorials/.github/upstream.repos
       cd ~/ws_tutorials
       rosdep init 2>/dev/null || true
       rosdep update && rosdep install -r --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
       colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
       source install/setup.bash

   .. note::

      Do not follow :ref:`create_colcon_workspace` inside a ``-release`` container unless you want to replace the Debian binaries — the host build guide removes ``ros-$ROS_DISTRO-moveit*`` and rebuilds MoveIt 2 from source.

   If you wish to enter the container through another terminal, use:

   .. code-block:: bash

       docker exec -it moveit2_container /bin/bash

Difference Between Release and Source Images
--------------------------------------------

For reference, the prebuilt ``moveit/moveit2:<distro>-release`` and ``moveit/moveit2:<distro>-source`` images are defined in the ``moveit2`` repository under :moveit_codedir:`.docker/release/Dockerfile <.docker/release/Dockerfile>` and :moveit_codedir:`.docker/source/Dockerfile <.docker/source/Dockerfile>` (with ``-source`` layered on top of :moveit_codedir:`.docker/ci/Dockerfile <.docker/ci/Dockerfile>` or :moveit_codedir:`.docker/ci-testing/Dockerfile <.docker/ci-testing/Dockerfile>`).

.. list-table::
   :header-rows: 1
   :widths: 18 41 41

   * - Aspect
     - ``moveit/moveit2:<distro>-release``
     - ``moveit/moveit2:<distro>-source``
   * - **Base image**
     - ``ros:<distro>-ros-base``
     - ``moveit/moveit2:<distro>-ci`` (``jazzy`` branch) or ``moveit/moveit2:<distro>-ci-testing`` (``lyrical`` / ``rolling`` on ``main``), which start from ``ros:<distro>-ros-base``
   * - **MoveIt installation**
     - Prebuilt Debian binaries installed via ``apt-get install -y "ros-<distro>-moveit-*" --no-install-recommends`` into ``/opt/ros/<distro>``
     - Built from source with ``colcon build`` (``Release``, ``BUILD_TESTING=OFF``, ``CMAKE_EXPORT_COMPILE_COMMANDS=ON``) into ``/root/ws_moveit/install``
   * - **MoveIt version**
     - Latest released apt packages synced to the ROS 2 package repository for that distro
     - Tip of the corresponding ``moveit2`` branch (e.g., ``jazzy`` for ``jazzy-source``, ``main`` for ``lyrical-source`` / ``rolling-source``), plus ``moveit_msgs`` and ``moveit_resources`` from ``moveit2.repos``
   * - **Workspace & source tree**
     - None (installed binaries under ``/opt/ros/<distro>`` only)
     - Full workspace at ``/root/ws_moveit`` (``src/``, ``build/``, ``install/``), ``WORKDIR /root/ws_moveit``, ``ENV ROS_UNDERLAY /root/ws_moveit/install``
   * - **Entrypoint**
     - Default ``/ros_entrypoint.sh`` sources ``/opt/ros/<distro>/setup.bash``
     - ``/ros_entrypoint.sh`` is updated to source ``/root/ws_moveit/install/setup.sh`` (or ``setup.bash`` on ``main``)
   * - **Extra tools & dependencies**
     - Minimal runtime dependencies (sets ``RTI_NC_LICENSE_ACCEPTED=yes``)
     - Inherits CI dev/build tools (``git``, ``wget``, ``curl``, ``sudo``, ``clang``, ``clang-format``, ``clang-tidy``, ``ccache``) and all MoveIt ``rosdep`` build/test dependencies
   * - **Typical use case**
     - Smaller image; running or building downstream packages against stable released MoveIt apt binaries
     - Larger image; developing against unreleased MoveIt commits, inspecting MoveIt source, or using ``/root/ws_moveit/install`` as a source underlay

.. note::

   Distro-specific images such as ``jazzy-release`` and ``jazzy-source`` are built from their respective ``moveit2`` distro branch (e.g., ``jazzy``), whereas ``lyrical`` and ``rolling`` images are built from ``main`` (where ``-release`` also enables ``ros2-testing-apt-source`` and ``-source`` inherits from ``-ci-testing``).

Further Reading
---------------
- For more information about Docker best practices with respect to MoveIt,
  refer to `this blog post <https://picknik.ai/ros/robotics/docker/2021/07/20/Vatan-Aksoy-Tezer-Docker.html>`_
  from Vatan Aksoy Tezer and Brennand Pierce.

- Browse all available prebuilt MoveIt 2 Docker image tags on `Docker Hub <https://hub.docker.com/r/moveit/moveit2/tags>`__.

- Building your own image from `.docker/Dockerfile <https://github.com/moveit/moveit2_tutorials/blob/{REPOS_FILE_BRANCH}/.docker/Dockerfile>`_ is only necessary if you need to customize the base image itself; for normal tutorial and development use, the prebuilt ``moveit/moveit2`` images are recommended.

Next Step
---------
If you came here from the Getting Started tutorial, return to :doc:`Getting Started </doc/tutorials/getting_started/getting_started>` to continue with the tutorials.
