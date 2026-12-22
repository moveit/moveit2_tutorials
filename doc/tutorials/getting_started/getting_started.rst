Getting Started
===============

Here, we will set up your environment for running the MoveIt 2 tutorials.

We recommend using the **official prebuilt MoveIt 2 Docker images** hosted on `Docker Hub <https://hub.docker.com/r/moveit/moveit2/tags>`__ as the default environment.
Using a prebuilt container avoids a 20--30 minute source build, requires no host ROS 2 installation, and comes with MoveIt 2 and the tutorial workspace ready to run.

Supported Distributions
-----------------------

.. include:: _supported_distros.rst

Use a Prebuilt Docker Container
-------------------------------

1. Follow the prerequisites in our :doc:`Docker Guide </doc/how_to_guides/how_to_setup_docker_containers_in_ubuntu>` to install Docker and ``docker compose``.
2. Create a working directory, download the compose configuration, and launch a prebuilt tutorial container (replace ``gpu`` with ``cpu`` if you do not have an NVIDIA GPU):

   .. code-block:: bash

     mkdir -p ~/moveit2_docker && cd ~/moveit2_docker
     wget https://raw.githubusercontent.com/moveit/moveit2_tutorials/{REPOS_FILE_BRANCH}/.docker/docker-compose.yml
     DOCKER_IMAGE={REPOS_FILE_BRANCH}-{DISTRO}-tutorial-source docker compose run --rm --name moveit2_container gpu

   For ROS 2 Jazzy (LTS), you can use ``DOCKER_IMAGE=main-jazzy-tutorial-source``.
   Note that ``--rm`` deletes the container (and any changes saved inside it, such as RViz configurations in the next tutorial) when you exit; omit ``--rm`` if you want to keep and restart the container later (see the :doc:`Docker Guide </doc/how_to_guides/how_to_setup_docker_containers_in_ubuntu>` for restart commands, additional image tags including ``-release`` and ``-source``, and usage details).

   The ``-tutorial-source`` command above is best for running the tutorials out of the box.
   If you want to write your own packages or test a local branch of ``moveit2_tutorials`` on top of a prebuilt MoveIt 2 image, follow :ref:`Use Your Own Code (Overlay Workspace) <doc/how_to_guides/how_to_setup_docker_containers_in_ubuntu:Use Your Own Code (Overlay Workspace)>`.

.. note::

   If you need to install ROS 2 and build MoveIt 2 from source directly on your host machine instead of using Docker, see :doc:`Build MoveIt 2 from Source on Your Host Machine </doc/tutorials/getting_started/build_from_source>`.

Next Step
---------
Nice job!
Next, we will :doc:`Visualize a robot with the interactive motion planning plugin for RViz </doc/tutorials/quickstart_in_rviz/quickstart_in_rviz_tutorial>`

.. toctree::
   :hidden:

   build_from_source
