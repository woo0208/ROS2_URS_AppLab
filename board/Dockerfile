# Board-side ROS 2 Jazzy /scan publisher for the UNO Q (Debian, arm64), adapted from PROJECT01.
# Build context: the App folder (see docker-compose.yml); Dockerfile.dockerignore limits it.
FROM ros:jazzy-ros-base AS runtime

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-diagnostic-msgs \
    && rm -rf /var/lib/apt/lists/*

FROM runtime AS build

ARG BUILD_TESTING=OFF
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake libmsgpack-cxx-dev python3-colcon-common-extensions \
    && if [ "$BUILD_TESTING" = ON ]; then \
      apt-get install -y --no-install-recommends ros-jazzy-laser-geometry; \
    fi \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /project
COPY board/ros2_ws/src board/ros2_ws/src
COPY sketch/urs_protocol.hpp sketch/urs_rpc.hpp sketch/
RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --base-paths board/ros2_ws/src --merge-install --install-base /opt/radar \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING="$BUILD_TESTING" \
    && if [ "$BUILD_TESTING" = ON ]; then \
      ctest --test-dir build/ultrasonic_radar --output-on-failure; \
    fi

FROM runtime
COPY --from=build /opt/radar /opt/radar
COPY --chmod=755 board/ros_entrypoint.sh /radar_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh", "/radar_entrypoint.sh"]
CMD ["ros2", "run", "ultrasonic_radar", "radar_node"]
