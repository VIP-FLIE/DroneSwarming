FROM ubuntu:24.04@sha256:261d8cb462e9e7dba34577fd5e443220b1d9cc650157958bbab4523a5c5124e2 AS ubuntu-base

FROM ubuntu-base AS runtime-deps

ENV ROS_DISTRO=jazzy LANG=C.UTF-8 LC_ALL=C.UTF-8
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN <<'BASH'
set -Eeuo pipefail
test "$(dpkg --print-architecture)" = arm64
source /etc/os-release
test "$VERSION_ID" = 24.04
export DEBIAN_FRONTEND=noninteractive
ros_apt_source_version=1.3.0
ros_apt_source_checksum=f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296
ros_apt_source_package="ros2-apt-source_${ros_apt_source_version}.noble_all.deb"
apt-get update -o APT::Update::Error-Mode=any
apt-get install -y --no-install-recommends ca-certificates curl
curl --fail --location --retry 3 \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_source_version}/${ros_apt_source_package}" \
    --output "/tmp/${ros_apt_source_package}"
printf '%s  %s\n' "$ros_apt_source_checksum" "/tmp/${ros_apt_source_package}" | sha256sum --check
dpkg -i "/tmp/${ros_apt_source_package}"
apt-get update -o APT::Update::Error-Mode=any
apt-get install -y --no-install-recommends \
    ros-jazzy-action-msgs ros-jazzy-geometry-msgs ros-jazzy-launch-ros \
    ros-jazzy-rclcpp-action ros-jazzy-rcl-interfaces ros-jazzy-rclpy \
    ros-jazzy-rmw-fastrtps-cpp ros-jazzy-ros2launch ros-jazzy-rosidl-default-runtime \
    ros-jazzy-std-msgs
apt-get purge -y --auto-remove curl
rm -rf /var/lib/apt/lists/* "/tmp/${ros_apt_source_package}"
install -d /usr/share/drone-swarming/build
dpkg-query -W -f='${binary:Package}\t${Version}\n' > /usr/share/drone-swarming/build/runtime-packages.tsv
BASH

FROM runtime-deps AS px4-builder

ENV CC=gcc CXX=g++ CMAKE_BUILD_PARALLEL_LEVEL=2
RUN <<'BASH'
set -Eeuo pipefail
export DEBIAN_FRONTEND=noninteractive
# The builder must link against the same shared libraries as the runtime.
cut -f1 /usr/share/drone-swarming/build/runtime-packages.tsv | xargs -r apt-mark hold
apt-get update -o APT::Update::Error-Mode=any
apt-get install -y --no-install-recommends \
    build-essential cmake git \
    python3-colcon-bash python3-colcon-package-selection python3-colcon-ros \
    ros-jazzy-ament-cmake ros-jazzy-ament-cmake-python ros-jazzy-rosidl-default-generators
rm -rf /var/lib/apt/lists/*
dpkg-query -W -f='${binary:Package}\t${Version}\n' > /usr/share/drone-swarming/build/builder-packages.tsv
g++ --version > /usr/share/drone-swarming/build/compiler.txt
BASH

WORKDIR /opt/drone/px4
RUN <<'BASH'
set -Eeo pipefail
px4_msgs_tag=v1.17.0
px4_msgs_revision=86d8239e962f6939e05c3737784f60c02fa884db
git clone --depth 1 --branch "$px4_msgs_tag" https://github.com/PX4/px4_msgs.git src/px4_msgs
test "$(git -C src/px4_msgs rev-parse HEAD)" = "$px4_msgs_revision"
printf '%s\t%s\n' "$px4_msgs_tag" "$px4_msgs_revision" > /usr/share/drone-swarming/build/px4-msgs.tsv
source /opt/ros/jazzy/setup.bash
colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
BASH

FROM px4-builder AS builder

WORKDIR /opt/drone/app
COPY src/ src/
RUN <<'BASH'
set -Eeo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/drone/px4/install/local_setup.bash
colcon build --packages-up-to drone_bringup --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DDRONE_LOG_MIN_SEVERITY=DEBUG
BASH

FROM runtime-deps AS ros-runtime-files

COPY deploy/pi/stage_ros_runtime.py deploy/pi/ros-runtime-packages.tsv /tmp/
RUN python3 /tmp/stage_ros_runtime.py

FROM ubuntu-base AS native-runtime

ENV ROS_DISTRO=jazzy LANG=C.UTF-8 LC_ALL=C.UTF-8
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN --mount=type=bind,source=deploy/pi/ubuntu-runtime-packages.tsv,target=/tmp/runtime-lock.tsv <<'BASH'
set -Eeuo pipefail
export DEBIAN_FRONTEND=noninteractive
mapfile -t runtime_packages < <(awk '{ print $1 "=" $2 }' /tmp/runtime-lock.tsv)
test "${#runtime_packages[@]}" -gt 0
apt-get update -o APT::Update::Error-Mode=any
apt-get install -y --no-install-recommends "${runtime_packages[@]}"
rm -rf /var/lib/apt/lists/*
install -d /usr/share/drone-swarming/build
dpkg-query -W -f='${binary:Package}\t${Version}\n' > /usr/share/drone-swarming/build/runtime-packages.tsv
BASH

FROM native-runtime AS runtime

ARG APP_REVISION
LABEL org.opencontainers.image.revision="${APP_REVISION}" \
    org.opencontainers.image.base.name="docker.io/library/ubuntu:24.04" \
    org.opencontainers.image.base.digest="sha256:0441d7a15b4d567b3e581c598cea45bd2f38cb2834c3b706550c8bebf075064f"

COPY --from=ros-runtime-files /staged/ /
COPY --from=builder /opt/drone/px4/install/ /opt/drone/px4/install/
COPY --from=builder /opt/drone/app/install/ /opt/drone/app/install/
COPY --from=builder /usr/share/drone-swarming/build/builder-packages.tsv \
    /usr/share/drone-swarming/build/compiler.txt \
    /usr/share/drone-swarming/build/px4-msgs.tsv /usr/share/drone-swarming/build/
COPY --from=runtime-deps /usr/share/drone-swarming/build/runtime-packages.tsv \
    /usr/share/drone-swarming/build/source-packages.tsv
COPY deploy/pi/ubuntu-runtime-packages.tsv /usr/share/drone-swarming/build/
COPY --chmod=0755 deploy/pi/entrypoint /usr/local/bin/drone-pi-entrypoint

RUN groupadd --gid 10001 drone \
    && useradd --uid 10001 --gid 10001 --create-home --shell /bin/bash drone

ENV HOME=/home/drone
WORKDIR /opt/drone
USER 10001:10001
ENTRYPOINT ["/usr/local/bin/drone-pi-entrypoint"]
