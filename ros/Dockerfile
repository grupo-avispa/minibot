# Runtime image of the ROS 2 part of Minibot: SLAM Toolbox + Nav2 + the Minibot packages.
# Build context must be this folder (ros/):
#   docker build -t ghcr.io/grupo-avispa/minibot:lyrical .
ARG BASE_IMAGE="ros:lyrical-ros-core"
ARG OVERLAY_WS=/opt/minibot_ws

# ROS packages that the Minibot launch files run (nav2_bringup, RViz and the rest of Nav2 are left out)
ARG ROS_PKGS="nav2-amcl nav2-map-server nav2-controller nav2-planner nav2-behaviors \
    nav2-bt-navigator nav2-velocity-smoother nav2-collision-monitor nav2-lifecycle-manager \
    nav2-regulated-pure-pursuit-controller nav2-navfn-planner nav2-smoother nav2-common \
    slam-toolbox robot-state-publisher xacro robot-localization"

# Build stage: full install with the development tools, only to build the packages and to list
# what is needed at runtime
FROM ${BASE_IMAGE} AS build
ARG DEBIAN_FRONTEND=noninteractive
ARG OVERLAY_WS
ARG ROS_PKGS

# Packages that the base image already has: they do not need to be shipped again
RUN dpkg-query -W -f='${Package}\n' | sort > /base-pkgs.txt

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-dev-tools ros-$ROS_DISTRO-ament-cmake \
    $(for p in $ROS_PKGS; do echo ros-$ROS_DISTRO-$p; done)

WORKDIR $OVERLAY_WS
COPY minibot_description src/minibot_description
COPY minibot_nav src/minibot_nav
RUN . /opt/ros/$ROS_DISTRO/setup.sh && \
    colcon build --cmake-args -DBUILD_TESTING=OFF

# Runtime files: the ROS packages that are not in the base image (without headers, docs and RViz)
# and the system libraries linked by them, found with ldd. This way no -dev package, compiler or
# Qt library ends up in the final image (the RViz plugin of slam_toolbox is the only thing that
# would pull them, and RViz is not in the image)
RUN . /opt/ros/$ROS_DISTRO/setup.sh && \
    for p in $ROS_PKGS; do echo ros-$ROS_DISTRO-$p; done | \
      xargs apt-cache depends --recurse --no-recommends --no-suggests --no-conflicts \
        --no-breaks --no-replaces --no-enhances | grep "^ros-$ROS_DISTRO-" | sort -u | \
      grep -v -E 'rviz|ogre|qt' | comm -23 - /base-pkgs.txt > /ros-packages.txt && \
    xargs -a /ros-packages.txt dpkg -L | grep -v -e '/include/' -e '\.a$' -e '/share/doc/' | \
      sort -u > /ros-files.txt && \
    tar -cf /ros-runtime.tar --no-recursion -T /ros-files.txt 2>/dev/null && \
    { grep -v -E 'rviz|ogre|qt|SlamToolboxPlugin' /ros-files.txt; find $OVERLAY_WS/install -type f; } | \
      xargs -r ldd 2>/dev/null | awk '/=> \//{print $3}' | sort -u | xargs -r readlink -f | \
      xargs -r dpkg-query -S 2>/dev/null | cut -d: -f1 | grep -v '^ros-' | sort -u > /apt-libs.txt && \
    xargs -a /ros-packages.txt apt-cache depends --no-recommends --no-suggests \
      | awk '/Depends: python3-/{print $2}' | grep -v typeshed | sort -u > /apt-python.txt && \
    sort -u /apt-libs.txt /apt-python.txt > /apt-runtime.txt

# Final image: the base image + the runtime files only
FROM ${BASE_IMAGE}
ARG DEBIAN_FRONTEND=noninteractive
ARG OVERLAY_WS
ENV OVERLAY_WS=${OVERLAY_WS}

COPY --from=build /apt-runtime.txt /tmp/apt-runtime.txt
RUN apt-get update && apt-get install -y --no-install-recommends $(cat /tmp/apt-runtime.txt) && \
    rm -rf /var/lib/apt/lists/* /tmp/apt-runtime.txt
RUN --mount=type=bind,from=build,source=/ros-runtime.tar,target=/tmp/ros-runtime.tar \
    tar -xf /tmp/ros-runtime.tar -C /
COPY --from=build ${OVERLAY_WS}/install ${OVERLAY_WS}/install

COPY ros_entrypoint.sh /
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
