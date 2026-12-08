ARG BASE_IMAGE=wam-ros2-docker:coled
FROM ${BASE_IMAGE}
USER root
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG BUILD_JOBS=2

RUN apt-get update && apt-get install -y --no-install-recommends libconfig++-dev \
    && rm -rf /var/lib/apt/lists/*

COPY deps/libbarrett /tmp/wam-deps/libbarrett
COPY deps/libgripper /tmp/wam-deps/libgripper
RUN cmake -S /tmp/wam-deps/libbarrett -B /tmp/wam-deps/barrett-build \
       -DCMAKE_BUILD_TYPE=Release -DWITH_PYTHON=OFF -DINSTALL_EXAMPLES=OFF -DINSTALL_SANDBOX=OFF \
    && cmake --build /tmp/wam-deps/barrett-build --parallel "${BUILD_JOBS}" \
    && cmake --install /tmp/wam-deps/barrett-build \
    && cmake -S /tmp/wam-deps/libgripper -B /tmp/wam-deps/gripper-build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/wam-deps/gripper-build --target gripper --parallel "${BUILD_JOBS}" \
    && cmake --install /tmp/wam-deps/gripper-build \
    && ldconfig \
    && rm -rf /tmp/wam-deps

WORKDIR /wam-teleop-ros2
COPY docker/colcon-defaults.yaml /etc/wam-teleop/colcon-defaults.yaml
ENV COLCON_DEFAULTS_FILE=/etc/wam-teleop/colcon-defaults.yaml
COPY docker/wam-teleop /usr/local/bin/wam-teleop
ENTRYPOINT ["/usr/local/bin/wam-teleop"]
CMD ["bash"]
