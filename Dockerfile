ARG PX4_BASE_IMAGE
FROM ${PX4_BASE_IMAGE} AS application

ARG UBUNTU_VERSION
ARG ROS_DISTRO
ARG CC=gcc
ARG CXX=g++
ARG PX4_VERSION
ARG PX4_MSGS_VERSION
ARG MICRO_XRCE_DDS_AGENT_VERSION
ARG RUFF_VERSION
ARG DRONE_LOG_MIN_SEVERITY=DEBUG

ENV ROS_DISTRO=${ROS_DISTRO} \
    CC=${CC} \
    CXX=${CXX} \
    PX4_DIR=/opt/PX4-Autopilot \
    TERM=xterm-256color \
    QT_QPA_PLATFORM=xcb \
    QT_X11_NO_MITSHM=1 \
    XDG_RUNTIME_DIR=/tmp/runtime-root \
    GZ_SIM_RESOURCE_PATH="/workspace/worlds:/workspace/worlds/models${GZ_SIM_RESOURCE_PATH:+:${GZ_SIM_RESOURCE_PATH}}"

SHELL ["/bin/bash", "-o", "pipefail", "-x", "-c"]

RUN apt-get update \
    && apt-get install --no-install-recommends -y clangd g++ libjsoncpp-dev util-linux \
    && rm -rf /var/lib/apt/lists/*

RUN source /etc/os-release \
    && test "$VERSION_ID" = "$UBUNTU_VERSION" \
    && source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && command -v MicroXRCEAgent \
    && grep -Fx "set(PACKAGE_VERSION \"${MICRO_XRCE_DDS_AGENT_VERSION#v}\")" \
        /usr/local/share/microxrcedds_agent/cmake/microxrcedds_agentConfigVersion.cmake \
    && git clone --depth 1 --branch "$PX4_VERSION" --recursive --shallow-submodules \
        https://github.com/PX4/PX4-Autopilot.git "$PX4_DIR" \
    && make -C "$PX4_DIR" px4_sitl_default \
    && test -x "$PX4_DIR/build/px4_sitl_default/bin/px4"

ARG MAVSDK_VERSION
ARG MAVSDK_AMD64_SHA256
ARG MAVSDK_SOURCE_REVISION

RUN <<'EOF'
set -Eeuo pipefail
if [[ ! "$MAVSDK_VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] ||
    [[ ! "$MAVSDK_AMD64_SHA256" =~ ^[0-9a-f]{64}$ ]] ||
    [[ ! "$MAVSDK_SOURCE_REVISION" =~ ^[0-9a-f]{40}$ ]]; then
    printf 'MAVSDK requires a release version, SHA-256 checksum, and full source commit.\n' >&2
    exit 2
fi
build_directory="$(mktemp -d /tmp/drone-mavsdk.XXXXXXXX)"
trap 'rm -rf -- "$build_directory"' EXIT
case "$(dpkg --print-architecture)" in
    amd64)
        package_path="$build_directory/mavsdk.deb"
        curl -fL --retry 3 \
            "https://github.com/mavlink/MAVSDK/releases/download/v${MAVSDK_VERSION}/libmavsdk-dev_${MAVSDK_VERSION}_ubuntu24.04_amd64.deb" \
            -o "$package_path"
        printf '%s  %s\n' "$MAVSDK_AMD64_SHA256" "$package_path" | sha256sum -c -
        dpkg -i "$package_path"
        ;;
    arm64)
        apt-get update
        apt-get install --no-install-recommends --no-upgrade -y \
            build-essential cmake git libssl-dev curl zip unzip autoconf libtool pkg-config python3
        git clone --depth 1 --branch "v${MAVSDK_VERSION}" --recursive \
            https://github.com/mavlink/MAVSDK.git "$build_directory/source"
        test "$(git -C "$build_directory/source" rev-parse HEAD)" = "$MAVSDK_SOURCE_REVISION"
        cmake -S "$build_directory/source/cpp" -B "$build_directory/build" \
            -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_MAVSDK_SERVER=OFF
        cmake --build "$build_directory/build" --parallel 2
        cmake --install "$build_directory/build"
        ldconfig
        ;;
    *)
        printf 'Unsupported MAVSDK architecture.\n' >&2
        exit 1
        ;;
esac
rm -rf /var/lib/apt/lists/*
EOF

WORKDIR /opt/px4_ros2

RUN mkdir -p src \
    && git clone --depth 1 --branch "$PX4_MSGS_VERSION" \
        https://github.com/PX4/px4_msgs.git src/px4_msgs \
    && source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && colcon build --symlink-install

WORKDIR /workspace

RUN apt-get update \
    && apt-get install --no-install-recommends -y python3-venv \
    && rm -rf /var/lib/apt/lists/* \
    && python3 -m venv /opt/ruff \
    && /opt/ruff/bin/python -m pip install --no-cache-dir "ruff==${RUFF_VERSION}" \
    && install -m 0755 /opt/ruff/bin/ruff /usr/local/bin/ruff

COPY src/ src/

RUN source "/opt/ros/${ROS_DISTRO}/setup.bash" \
    && source /opt/px4_ros2/install/setup.bash \
    && colcon build --symlink-install --cmake-args \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        "-DDRONE_LOG_MIN_SEVERITY=${DRONE_LOG_MIN_SEVERITY}"

RUN chown -R ubuntu:ubuntu /workspace/build /workspace/install /workspace/log

RUN printf 'source "/opt/ros/%s/setup.bash"\n' "$ROS_DISTRO" >> /etc/bash.bashrc

RUN cat >> /etc/bash.bashrc <<'EOF'
source /opt/px4_ros2/install/setup.bash
source /workspace/install/setup.bash
EOF

RUN cat >> /root/.bashrc <<'EOF'
PS1='\[\033[01;32m\]\u@\h\[\033[00m\]:\[\033[01;34m\]\w\[\033[00m\]\$ '
EOF

RUN install -d -m 0700 "$XDG_RUNTIME_DIR"

FROM application AS mac-simulation

RUN apt-mark hold $(dpkg-query -W -f='${binary:Package}\n') \
    && apt-get update \
    && apt-get install --no-install-recommends --no-upgrade -y \
        tigervnc-standalone-server novnc websockify openbox xterm dbus-x11 \
        mesa-utils libgl1-mesa-dri x11-utils \
    && rm -rf /var/lib/apt/lists/*

COPY scripts/mac-desktop /usr/local/bin/drone-mac-desktop
CMD ["bash", "/usr/local/bin/drone-mac-desktop"]

FROM application AS default
