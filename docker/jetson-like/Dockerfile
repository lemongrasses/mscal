# The Jetson's build environment (device snapshot of 2026-10-20: Orin NX, JetPack 6.2 / L4T R36.4.3)
# as an ARM64 image — the same package set as the CI job "jetson-like". On an x86 PC it runs under
# QEMU (slow, but bit-exact ARM64 floating point). No Tegra kernel, GPU or sensors.
#
#   scripts/docker_check.sh [headless|dev]
FROM --platform=linux/arm64 ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl gpg \
 && curl -fsSL https://repo.download.nvidia.com/jetson/jetson-ota-public.asc \
      | gpg --dearmor -o /usr/share/keyrings/jetson-ota.gpg \
 && echo "deb [arch=arm64 signed-by=/usr/share/keyrings/jetson-ota.gpg] https://repo.download.nvidia.com/jetson/common r36.4 main" \
      > /etc/apt/sources.list.d/jetson-common.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git pkg-config \
      libeigen3-dev libyaml-cpp-dev python3 python3-numpy python3-opencv \
      libopencv=4.8.0-1-g6371ee1 libopencv-dev=4.8.0-1-g6371ee1 \
      qtbase5-dev \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
