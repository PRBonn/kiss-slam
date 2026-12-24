# KISS-SLAM (IROS 2025) on NCLT 2012-01-08, the sequence of Table I of the paper. CPU only, no display.
#
#   docker build -t osrr/prbonn__kiss-slam:demo .
#   python3 docker/fetch_data.py <data>          # 7.6 GB, needs 25 GB of free disk while it runs
#   mkdir -p <out>
#   docker run --rm --user "$(id -u):$(id -g)" \
#       -v <data>:/data:ro -v <out>:/out osrr/prbonn__kiss-slam:demo
#
# The run takes KISS-SLAM and then KISS-ICP alone through the complete sequence, and scores both.
# It took about two hours on shared machines (3 CPUs of an i7-11700KF, or an i7-7700T).
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential ca-certificates git python3-dev python3-pip \
        libeigen3-dev libsuitesparse-dev libgl1 libglib2.0-0 libgomp1 libusb-1.0-0 libx11-6 \
    && rm -rf /var/lib/apt/lists/*

# Versions of July 2025, when the authors tagged IROS25. Without the pins pip takes KISS-ICP 1.3 and
# MapClosures 2.2, which are newer than the paper. The option --refuse-scans of the current code
# (occupancy grids, not used here) needs MapClosures 2.1 or later.
RUN python3 -m pip install "pip==25.1.1" \
    && python3 -m pip install "kiss-icp==1.2.3" "map-closures==2.0.2" "open3d==0.19.0" "numpy==1.26.4" \
        "scipy==1.15.3" "matplotlib==3.10.3" "evo==1.31.1" "PyYAML==6.0.2" "pydantic==2.11.7" \
        "pydantic-settings==2.10.1" "typer==0.16.0" "click==8.1.8"

# scikit-build-core 1.x refuses the key cmake.minimum-version of pyproject.toml, so the build tools
# are pinned too (PIP_CONSTRAINT also holds inside the isolated build environment of pip).
COPY CMakeLists.txt pyproject.toml README.md LICENSE /opt/kiss-slam/
COPY kiss_slam /opt/kiss-slam/kiss_slam
RUN printf '%s\n' scikit-build-core==0.11.5 pybind11==2.13.6 cmake==3.31.6 ninja==1.11.1.4 > /tmp/build.txt \
    && PIP_CONSTRAINT=/tmp/build.txt CMAKE_BUILD_PARALLEL_LEVEL=2 \
        python3 -m pip install --no-deps /opt/kiss-slam \
    && rm /tmp/build.txt && install -d -m 1777 /out

COPY docker /opt/kiss-slam/docker

ENV HOME=/tmp MPLBACKEND=Agg MPLCONFIGDIR=/tmp/matplotlib PYTHONUNBUFFERED=1
USER 1000:1000
WORKDIR /out
CMD ["bash", "/opt/kiss-slam/docker/run_demo.sh"]
