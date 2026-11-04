# Cross-compiler for the Jetson-like ARM64 build (scripts/cross_check.sh): an x86_64 Ubuntu 22.04 with GCC 11
# for aarch64 (the Jetson's GCC 11.4) and, as the sysroot, the /usr of the Jetson-like image
# (docker/jetson-like: NVIDIA's OpenCV 4.8.0, Eigen, yaml-cpp, Qt 5.15.3 exactly as there). Compiling runs at
# native speed; the tests then run in the Jetson-like image itself (emulated), on the same build tree.
#
#   docker build -t mscal-cross-arm64 docker/cross-arm64        (after mscal-jetson-like exists)
FROM --platform=linux/arm64 mscal-jetson-like AS target

FROM --platform=linux/amd64 ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      gcc-11-aarch64-linux-gnu g++-11-aarch64-linux-gnu binutils-aarch64-linux-gnu \
      cmake ninja-build ccache git ca-certificates python3 pkg-config \
 && rm -rf /var/lib/apt/lists/*
# Sysroot: the target's /usr (merged-/usr layout, as on Ubuntu 22.04).
COPY --from=target /usr /sysroot/usr
RUN ln -s usr/lib /sysroot/lib && ln -s usr/bin /sysroot/bin && ln -s usr/sbin /sysroot/sbin
# For an ARM64 tool the build might run (QEMU via the host's binfmt): libraries from the sysroot.
ENV QEMU_LD_PREFIX=/sysroot
WORKDIR /src
