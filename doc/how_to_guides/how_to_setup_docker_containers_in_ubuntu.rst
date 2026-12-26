How to Set Up MoveIt 2 Docker Containers in Ubuntu
===================================================
This guide walks you through running MoveIt 2 inside a Docker container using the official prebuilt Docker images hosted on `Docker Hub (moveit/moveit2) <https://hub.docker.com/r/moveit/moveit2/tags>`__.
Using a prebuilt image lets you get an isolated MoveIt 2 environment up and running in minutes without having to build MoveIt 2 or a custom Docker image yourself.

Learning Objectives
-------------------

- How to use ``docker compose`` with prebuilt ``moveit/moveit2`` Docker images to run MoveIt 2 and the tutorials
- How to bind-mount and build your own ROS 2 packages (or a custom branch of ``moveit2_tutorials``) in an overlay workspace on top of a prebuilt image
- How to read and edit tutorial or workspace files when working inside a Docker container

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

2. Open a terminal session, create a working directory, and download ``docker-compose.yml``:

  .. code-block:: bash

    mkdir -p ~/moveit2_docker && cd ~/moveit2_docker
    wget https://raw.githubusercontent.com/moveit/moveit2_tutorials/{REPOS_FILE_BRANCH}/.docker/docker-compose.yml

3. Launch a container using one of the prebuilt ``moveit/moveit2`` images from `Docker Hub <https://hub.docker.com/r/moveit/moveit2/tags>`__ (you may need to hyphenate ``docker-compose`` if using compose V1):

   .. code-block:: bash

    DOCKER_IMAGE={REPOS_FILE_BRANCH}-{DISTRO}-tutorial-source docker compose run --rm --name moveit2_container gpu

   Docker will automatically pull the prebuilt image from Docker Hub. You can replace ``DOCKER_IMAGE`` with any tag from `moveit/moveit2 tags <https://hub.docker.com/r/moveit/moveit2/tags>`__, such as:

   - **Tutorial images** (MoveIt 2 + completed tutorials prebuilt): ``main-jazzy-tutorial-source``, ``main-rolling-tutorial-source``, or ``humble-humble-tutorial-source`` (following ``<branch>-<ros_distro>-tutorial-source``).
   - **Source images** (MoveIt 2 built from source, ready for your own workspace): ``lyrical-source``, ``jazzy-source``, or ``rolling-source``.
   - **Release images** (MoveIt 2 installed via Debian binaries): ``jazzy-release``, ``humble-release``, or ``rolling-release``.

   .. note::

      The ``DOCKER_IMAGE`` behavior defaults to the image path to be prefixed with ``moveit/moveit2:`` (full path becomes ``moveit/moveit2:${DOCKER_IMAGE}``).
      To run a custom or user-defined image (such as a local build or an image from another registry), set ``DOCKER_IMAGE_FULL`` instead (requires Docker Compose v2+):

      .. code-block:: bash

         DOCKER_IMAGE_FULL=my_custom_image:tag docker compose run --rm --name moveit2_container gpu

      On platforms where Docker Compose v2 is not available (for example, legacy ``docker-compose`` v1, which does not support nested variable substitution), modify your local ``docker-compose.yml`` directly and replace ``image: ${DOCKER_IMAGE_FULL:-moveit/moveit2:${DOCKER_IMAGE}}`` on the ``cpu`` / ``gpu`` service with your image name, for example:

      .. code-block:: yaml

         image: my_custom_image:tag

   Similarly, you can replace the ``gpu`` service name with ``cpu`` if you do not wish to run using NVIDIA GPU drivers, and you can change the name of the container by replacing ``moveit2_container``.
   The ``--rm`` argument removes the container when you stop (or exit) it; omit ``--rm`` if you want to keep your modified container on disk and restart it later using ``docker start -ai moveit2_container``.

4. You should now be inside of your Docker container, in the workspace directory. If you used a ``-tutorial-source`` image, the completed :doc:`Planning Around Objects </doc/tutorials/planning_around_objects/planning_around_objects>` and :doc:`Pick and Place with MoveIt Task Constructor </doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor>` tutorials are already built and ready to run — go ahead and try one of the launch commands like ``ros2 launch moveit2_tutorials demo.launch.py``.
   If you used a ``-source`` or ``-release`` image, see :ref:`Use Your Own Code (Overlay Workspace) <doc/how_to_guides/how_to_setup_docker_containers_in_ubuntu:Use Your Own Code (Overlay Workspace)>` below to build your own packages or ``moveit2_tutorials`` on top of the prebuilt MoveIt underlay.

   If you wish to enter the container through another terminal, use:

   .. code-block:: bash

       docker exec -it moveit2_container /bin/bash

   *(Note: ``docker exec`` bypasses the container entrypoint, so source the workspace in the new shell: ``source /root/ws_moveit/install/setup.bash`` for ``-source`` / ``-tutorial-source`` images, ``source ~/ws_tutorials/install/setup.bash`` if using an overlay workspace, or ``source /opt/ros/$ROS_DISTRO/setup.bash`` for ``-release`` images.)*

Use Your Own Code (Overlay Workspace)
-------------------------------------

The ``-tutorial-source`` images are designed for **running the tutorials out of the box**.
When you want to **write your own ROS 2 packages** (such as ``hello_moveit`` in :doc:`Your First C++ MoveIt Project </doc/tutorials/your_first_project/your_first_project>`) or **test a local branch or pull request of ``moveit2_tutorials``**, use a ``-source`` or ``-release`` image together with a **host bind-mounted overlay workspace** (``~/ws_tutorials``).
This keeps the container's prebuilt MoveIt underlay intact (``/root/ws_moveit/install`` in ``-source`` images or ``/opt/ros/$ROS_DISTRO`` in ``-release`` images), lets you edit files with your host editor, and preserves your source code on the host even when running with ``--rm``.

1. Start a container with your host source directory bind-mounted into ``/root/ws_tutorials/src`` (replace ``gpu`` with ``cpu`` if you do not have an NVIDIA GPU, or use ``{DISTRO}-release`` for Debian MoveIt binaries):

   - **Custom host workspace or packages:**

     .. code-block:: bash

         mkdir -p ~/ws_tutorials/src
         DOCKER_IMAGE={DISTRO}-source docker compose run --rm \
           -v "$HOME/ws_tutorials/src:/root/ws_tutorials/src" \
           --name moveit2_container gpu

   - **Local checkout / fork / PR of ``moveit2_tutorials``** (run from the directory containing ``docker-compose.yml``, replacing ``/path/to/moveit2_tutorials`` with your local checkout path — or ``$PWD`` if ``docker-compose.yml`` is in the same directory; no host ``mkdir -p ~/ws_tutorials/src`` is needed because Docker creates ``/root/ws_tutorials/src`` in the container):

     .. code-block:: bash

         DOCKER_IMAGE={DISTRO}-source docker compose run --rm \
           -v "/path/to/moveit2_tutorials:/root/ws_tutorials/src/moveit2_tutorials" \
           --name moveit2_container gpu

     *(If you prefer to clone inside the container instead of bind-mounting, omit ``-v ...`` and run ``mkdir -p ~/ws_tutorials/src && git clone -b {REPOS_FILE_BRANCH} https://github.com/moveit/moveit2_tutorials ~/ws_tutorials/src/moveit2_tutorials`` inside the container.)*

2. Inside the container, build only the overlay workspace:

   .. code-block:: bash

       # Refresh apt package lists (cleared in all prebuilt images) before rosdep install;
       # ros-dev-tools ensures colcon/vcs/rosdep are available
       apt-get update && apt-get install -y ros-dev-tools
       cd ~/ws_tutorials
       # Only if building moveit2_tutorials: import its non-MoveIt tutorial dependencies
       if [ -f src/moveit2_tutorials/.github/upstream.repos ]; then
         vcs import --skip-existing src < src/moveit2_tutorials/.github/upstream.repos
       fi
       rosdep init 2>/dev/null || true
       rosdep update && rosdep install -r --from-paths src --ignore-src --rosdistro "$ROS_DISTRO" -y
       colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
       source install/setup.bash

   - If you are specifically testing changes to ``moveit2_tutorials.repos`` (rather than ``.github/upstream.repos``), replace the ``vcs import`` step above with the following so ``vcs`` skips the MoveIt repositories already provided by the prebuilt underlay (without cloning or rebuilding MoveIt 2):

     .. code-block:: bash

         mkdir -p src/moveit2 src/moveit_msgs src/moveit_resources
         vcs import --skip-existing src < src/moveit2_tutorials/moveit2_tutorials.repos
         rmdir src/moveit2 src/moveit_msgs src/moveit_resources

     *(Alternatively, in a ``-source`` image you can mount ``moveit2_tutorials`` into ``/root/ws_moveit/src/moveit2_tutorials`` and run ``colcon build --packages-skip-build-finished --cmake-args -DCMAKE_BUILD_TYPE=Release`` from ``~/ws_moveit`` so ``colcon`` does not reconfigure and rebuild the prebuilt MoveIt 2 packages.)*
   - Because the container runs as ``root``, prefer creating and editing source files on your host (or run ``sudo chown -R "$(id -u):$(id -g)" ~/ws_tutorials/src`` on the host if you created files inside the container).

.. note::

   Do not follow :ref:`create_colcon_workspace` inside a ``-release`` container unless you want to replace the Debian binaries — the host build guide removes ``ros-$ROS_DISTRO-moveit*`` and rebuilds MoveIt 2 from source.

Reading and Editing Files in the Container
------------------------------------------

Prebuilt ``moveit/moveit2`` images are minimal and do not include a graphical text editor, ``nano``, or ``vim`` by default. Use whichever option below fits your workflow:

1. **Edit bind-mounted files on your host (recommended):**
   If you launched the container with ``-v "$HOME/ws_tutorials/src:/root/ws_tutorials/src"``, ``/root/ws_tutorials/src/hello_moveit/src/hello_moveit.cpp`` inside the container is the exact same file as ``~/ws_tutorials/src/hello_moveit/src/hello_moveit.cpp`` on your host. Open and edit it directly with any editor on your host (VS Code, ``gedit``, ``vim``, etc.).

   .. note::

      Because the container runs as ``root``, files created inside the container (for example by ``ros2 pkg create`` or ``vcs import``) will be owned by ``root`` on the host. If your host editor fails to save with a permission error, claim ownership on your host:

      .. code-block:: bash

          sudo chown -R "$(id -u):$(id -g)" ~/ws_tutorials/src

2. **Attach VS Code to the running container:**
   To inspect or edit files that live inside the container filesystem (such as ``/root/ws_moveit/src/moveit2_tutorials/...`` or the prebuilt ``/root/ws_moveit/src/hello_moveit/...`` in a ``-tutorial-source`` image), install the `Dev Containers <https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-containers>`_ extension in VS Code and run **Dev Containers: Attach to Running Container...** targeting ``moveit2_container``.

3. **Read and edit from the container shell (CLI):**

   - **Read a file without installing anything:** use ``less`` or ``cat``, e.g.:

     .. code-block:: bash

         less /root/ws_moveit/src/hello_moveit/src/hello_moveit.cpp

   - **Edit a file inside the container:** refresh the cleared apt cache first and install a lightweight terminal editor such as ``nano`` (or ``vim``):

     .. code-block:: bash

         apt-get update && apt-get install -y nano
         nano /root/ws_tutorials/src/hello_moveit/src/hello_moveit.cpp

     *(If your container was started with ``--rm``, changes saved outside a host bind-mount are lost when the container exits.)*

   - **Copy a single file between the container and your host:** run ``docker cp`` on the host, for example:

     .. code-block:: bash

         docker cp moveit2_container:/root/ws_moveit/src/hello_moveit/src/hello_moveit.cpp .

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
