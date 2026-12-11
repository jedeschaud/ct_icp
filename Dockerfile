# CT-ICP (ICRA 2022) -- library, run_odometry and unit tests, CPU only, headless.
#
# Build (the Kitware superbuild of glog/Eigen/Ceres/yaml-cpp/... is pinned and built with 3 jobs):
#   docker build --progress=plain -t osrr/jedeschaud__ct_icp:demo .
#
# Demo: KITTI odometry sequence 04 (== KITTI raw 2011_09_30_drive_0016_sync, 271 scans), public
# KITTI S3 files (~1.14 GB, no account). The .bin scans are converted to the PLY "frames" layout the
# repository expects (per-point timestamps from the azimuth, as in the paper's KITTI-raw setup), then
# run_odometry is run with the paper's driving profile and the built-in KITTI metric is checked.
#   docker run --rm --cpus=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo
#   (zips may be pre-placed in <data>/dl/ to skip the download; results go to <data>/out/)
#
# Other entry points:
#   docker run --rm --cpus=3 osrr/jedeschaud__ct_icp:demo /ct_icp/docker/run_tests.sh     # gtest unit tests
#   docker run --rm --cpus=3 -v <data>:/data osrr/jedeschaud__ct_icp:demo run_odometry -c /data/out/kitti_raw_04.yaml
#       (config rendered by run_demo.sh from docker/kitti_raw_04.yaml.in)
#   Optional baseline (KISS-ICP, pip, separate image) on the same scans: see docker/baseline_kiss_icp.sh
#
# Env for the demo: THREADS (ceres threads, default 1 = paper's single-thread timing),
#                   MAX_RTE (PASS threshold on the mean KITTI RTE in %, default 1.0)

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates wget unzip \
        python3 python3-numpy procps time \
    && rm -rf /var/lib/apt/lists/*

# ---- Dependencies: Kitware MappingResearchKEU Superbuild, pinned (ct_icp's superbuild/ tracks its master).
# Same options as ct_icp/superbuild/CMakeLists.txt; the hard-coded "--parallel 6" is lowered to 3 and
# the external projects are built one at a time (outer make without -j) -> at most 3 compile jobs.
ARG SUPERBUILD_COMMIT=08e0fea43bb320d62b60cdce17f60656f6dcf688
ARG JOBS=3
RUN git clone https://gitlab.kitware.com/keu-computervision/MappingResearchKEU/Superbuild.git /opt/superbuild-src \
    && cd /opt/superbuild-src && git checkout ${SUPERBUILD_COMMIT} \
    && sed -i -E "s/--parallel [0-9]+/--parallel ${JOBS}/" CMakeLists.txt \
    && cmake -S . -B /opt/superbuild-build -DCMAKE_BUILD_TYPE=Release \
        -DSUPERBUILD_INSTALL_DIR=/opt/ct_icp/install \
        -DDEFAULT_LIB_OPTION=OFF -DWITH_GLOG=ON -DWITH_EIGEN=ON -DWITH_CERES=ON -DWITH_YAML_CPP=ON \
        -DWITH_GTEST=ON -DWITH_TCLAP=ON -DWITH_TESSIL=ON -DWITH_TINYPLY=ON -DWITH_NANOFLANN=ON \
        -DWITH_COLORMAP=ON -DWITH_CEREAL=ON -DWITH_VIZ3D=OFF \
    && cmake --build /opt/superbuild-build --config Release --target install \
    && rm -rf /opt/superbuild-build

# ---- Newer CMake for CT-ICP itself: cmake/external.cmake calls get_target_property(IMPORTED_RELEASE_LOCATION)
# on INTERFACE targets (tclap, robin_map, ...), an error with Ubuntu 20.04's CMake 3.16 (allowed since 3.19).
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip && rm -rf /var/lib/apt/lists/* \
    && pip3 install --no-cache-dir cmake==3.24.3 && hash -r && cmake --version

# ---- CT-ICP library + run_odometry + tests
# (sources copied by directory so that editing docker/ does not trigger a rebuild)
COPY CMakeLists.txt /ct_icp/
COPY cmake /ct_icp/cmake
COPY include /ct_icp/include
COPY src /ct_icp/src
COPY command /ct_icp/command
COPY test /ct_icp/test
COPY config /ct_icp/config
RUN cmake -S /ct_icp -B /ct_icp/cmake-build-release -DCMAKE_BUILD_TYPE=Release \
        -DSUPERBUILD_INSTALL_DIR=/opt/ct_icp/install \
    && cmake --build /ct_icp/cmake-build-release --target install --config Release --parallel ${JOBS}

COPY docker /ct_icp/docker
RUN chmod +x /ct_icp/docker/*.sh
ENV PATH=/opt/ct_icp/install/CT_ICP/bin:$PATH
WORKDIR /ct_icp
CMD ["/ct_icp/docker/run_demo.sh"]
