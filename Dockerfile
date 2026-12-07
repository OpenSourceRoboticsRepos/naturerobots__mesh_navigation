# Mesh Navigation (MeshNav) -- ROS 2 Humble, headless replication image for
# "Continuous Shortest Path Vector Field Navigation on 3D Triangular Meshes
#  for Mobile Robots" (Puetz et al., ICRA 2021): CVP vs. Dijkstra mesh planners.
#
# Build (from the repo root, ~15-20 min with 3 jobs):
#   docker build --progress=plain -t osrr/naturerobots__mesh_navigation:demo .
#
# Run the headless planner benchmark (default CMD). It loads the outdoor mesh
# maps of naturerobots/mesh_navigation_tutorials (downloaded at build time),
# plans N random start/goal pairs per map with Dijkstra and CVP through the
# move_base_flex get_path action, prints length / smoothness / planning time,
# and ends with "[demo] RESULT: PASS|FAIL":
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 --name osrr_meshnav \
#       osrr/naturerobots__mesh_navigation:demo
#   docker run --rm --cpus=3 -e ROS_DOMAIN_ID=370 -e PAIRS=20 -e MAPS="stone_quarry_brockum physics_campus_uos" \
#       osrr/naturerobots__mesh_navigation:demo
#
# Unit tests (mesh_map, mesh_layers gtests):
#   docker run --rm --cpus=3 osrr/naturerobots__mesh_navigation:demo /docker/run_tests.bash
#
# Source deps: lvr2 and move_base_flex come as Humble binaries; mesh_msgs and
# mesh_msgs_conversions (mesh_tools) are not released for Humble and are built
# from a pinned commit (rviz plugins skipped, headless).

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}
ARG ROS_DISTRO
ARG MESH_TOOLS_COMMIT=88991f58a9f9190898eb61595474e05a4990076b
ARG TUTORIALS_COMMIT=02d79eee416931752f1484e107602141c868863a
ARG JOBS=3

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        curl git python3-colcon-common-extensions python3-numpy \
        ros-${ROS_DISTRO}-lvr2 \
        ros-${ROS_DISTRO}-mbf-abstract-nav ros-${ROS_DISTRO}-mbf-simple-nav \
        ros-${ROS_DISTRO}-mbf-msgs ros-${ROS_DISTRO}-mbf-utility \
        ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-tf2-geometry-msgs \
    && rm -rf /var/lib/apt/lists/*

# Outdoor mesh maps of the Pluto robot (Botanical Garden, Stone Quarry, Physics Campus;
# ~110 MB, Git LFS objects of naturerobots/mesh_navigation_tutorials at a pinned commit)
RUN mkdir -p /maps && cd /maps && for m in botanical_garden_osnabrueck stone_quarry_brockum physics_campus_uos; do \
      curl -fsSL -o $m.ply https://media.githubusercontent.com/media/naturerobots/mesh_navigation_tutorials/${TUTORIALS_COMMIT}/mesh_navigation_pluto/maps/$m.ply ; \
    done && ls -la /maps

WORKDIR /ws/src
# mesh_tools: only message + conversion packages (no rviz plugins)
RUN git clone https://github.com/naturerobots/mesh_tools.git /tmp/mesh_tools \
    && git -C /tmp/mesh_tools checkout ${MESH_TOOLS_COMMIT} \
    && mv /tmp/mesh_tools/mesh_msgs /tmp/mesh_tools/mesh_msgs_conversions /ws/src/ \
    && rm -rf /tmp/mesh_tools

# copy only the ROS packages, so edits in docker/ do not invalidate the build cache
COPY cvp_mesh_planner /ws/src/mesh_navigation/cvp_mesh_planner
COPY dijkstra_mesh_planner /ws/src/mesh_navigation/dijkstra_mesh_planner
COPY mbf_mesh_core /ws/src/mesh_navigation/mbf_mesh_core
COPY mbf_mesh_nav /ws/src/mesh_navigation/mbf_mesh_nav
COPY mesh_controller /ws/src/mesh_navigation/mesh_controller
COPY mesh_layers /ws/src/mesh_navigation/mesh_layers
COPY mesh_map /ws/src/mesh_navigation/mesh_map
COPY mesh_navigation /ws/src/mesh_navigation/mesh_navigation

RUN apt-get update \
    && rosdep install --from-paths /ws/src --ignore-src -r -y --rosdistro ${ROS_DISTRO} \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --parallel-workers 1 --event-handlers console_direct- \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
         --packages-up-to mesh_navigation

COPY docker /docker
RUN chmod +x /docker/*.bash /docker/*.py

# FastDDS port mapping that allows ROS_DOMAIN_ID > 232 (see docker/fastdds.xml)
ENV ROS_DISTRO=${ROS_DISTRO} \
    FASTRTPS_DEFAULT_PROFILES_FILE=/docker/fastdds.xml
CMD ["/docker/run_demo.bash"]
