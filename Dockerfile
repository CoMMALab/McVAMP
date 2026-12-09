# McVAMP (IROS 2026) -- SIMD manifold-constrained motion planning, C++ experiments + OMPL baselines.
# CPU only (AVX2). No GPU, no ROS.
#
# Build (from the repo root; the vamp submodule is cloned inside the image at the pinned commit):
#   docker build --progress=plain -t osrr/commalab__mcvamp:demo .
#
# Default demo (headless, self-terminating, ~5-10 min; prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_mcvamp osrr/commalab__mcvamp:demo
#   docker run --rm --name osrr_mcvamp -e FULL=1 osrr/commalab__mcvamp:demo   # all 1000 plane problems etc.
#
# Individual binaries (in /mcvamp/build/experiments/bin):
#   docker run --rm osrr/commalab__mcvamp:demo benchmark_maze
#   docker run --rm osrr/commalab__mcvamp:demo benchmark_line_plane --problems=line
#   docker run --rm osrr/commalab__mcvamp:demo ompl_constrained_statespace --scene=maze --time=100
#   docker run --rm osrr/commalab__mcvamp:demo ompl_pinocchio --time=50
#
# Notes: vamp compiles with -march=native by default; VAMP_ARCH below pins x86-64-v3 (AVX2/FMA)
# so the image runs on any AVX2 host. OMPL 1.7.0 (stock, built from source) already declares
# Constraint::project(State*) virtual, which the "vamp OMPL fork" was needed for.
# Pinocchio 3.4.0 is built from source with the same -march (see below).

FROM ubuntu:24.04

ARG JOBS=3
ARG VAMP_COMMIT=6b454dcc415f635b9e12f3487f2f5ad32a378e3f
ARG OMPL_VERSION=1.7.0
ARG VAMP_ARCH="-march=x86-64-v3 -mavx2"

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j${JOBS} \
    CMAKE_BUILD_PARALLEL_LEVEL=${JOBS}

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ninja-build git ca-certificates curl gnupg \
        libeigen3-dev libboost-serialization-dev libboost-filesystem-dev \
        libboost-system-dev libboost-program-options-dev libboost-test-dev \
        nlohmann-json3-dev python3 \
    && rm -rf /var/lib/apt/lists/*

# Pinocchio 3.4.0 from source, compiled with the same -march as vamp: prebuilt (robotpkg 4.1 / pip)
# pinocchio is built for baseline x86-64 and its Model layout/alignment does not match a TU compiled
# with AVX2 (ompl_pinocchio segfaulted in Model copy). Template instantiation off: header-only + parsers.
RUN apt-get update && apt-get install -y --no-install-recommends liburdfdom-dev \
    && rm -rf /var/lib/apt/lists/* \
    && git clone --depth 1 --recursive -b v3.4.0 https://github.com/stack-of-tasks/pinocchio.git /tmp/pin \
    && cmake -S /tmp/pin -B /tmp/pin/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_CXX_FLAGS="${VAMP_ARCH}" -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_TESTING=OFF \
        -DENABLE_TEMPLATE_INSTANTIATION=OFF -DBUILD_WITH_COLLISION_SUPPORT=OFF -DBUILD_UTILS=OFF \
        -DBUILD_BENCHMARK=OFF -DBUILD_DOCUMENTATION=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/pin/build -j${JOBS} && cmake --install /tmp/pin/build && rm -rf /tmp/pin

# OMPL from source (stock 1.7.0 has the virtual Constraint::project(State*)).
RUN git clone --depth 1 -b ${OMPL_VERSION} https://github.com/ompl/ompl.git /tmp/ompl \
    && cmake -S /tmp/ompl -B /tmp/ompl/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DOMPL_BUILD_DEMOS=OFF -DOMPL_BUILD_TESTS=OFF -DOMPL_BUILD_PYBINDINGS=OFF \
        -DOMPL_REGISTRATION=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/ompl/build -j${JOBS} && cmake --install /tmp/ompl/build \
    && rm -rf /tmp/ompl

# experiments/ from the repo (submodules are SSH URLs and not checked out) + vamp at the pinned commit.
COPY experiments /mcvamp/experiments
RUN git clone https://github.com/CoMMALab/vamp.git /mcvamp/vamp \
    && git -C /mcvamp/vamp checkout ${VAMP_COMMIT} && rm -rf /mcvamp/vamp/.git

WORKDIR /mcvamp
RUN OMPL_DIR=$(dirname $(find /usr/local -name omplConfig.cmake | head -1)) \
    && cmake -S experiments -B build/experiments -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DVAMP_ARCH="${VAMP_ARCH}" \
        -DEXPERIMENTS_BUILD_OMPL=ON -Dompl_DIR=${OMPL_DIR} -DEXPERIMENTS_BUILD_PINOCCHIO=ON \
    && cmake --build build/experiments -j${JOBS} --target \
        rrtc_example crrtc_spheres crrtc_maze benchmark_maze benchmark_line_plane \
        bimanual_panda_planning digit_transport iiwa_bimanual_planning \
        ompl_unconstrained ompl_constrained_projected ompl_constrained_statespace \
    && cmake --build build/experiments --target ompl_pinocchio

COPY README.md /mcvamp/README.md
COPY docker /mcvamp/docker
ENV PATH=/mcvamp/build/experiments/bin:${PATH} \
    VAMP_ROOT=/mcvamp/vamp
CMD ["bash", "/mcvamp/docker/run_demo.sh"]
