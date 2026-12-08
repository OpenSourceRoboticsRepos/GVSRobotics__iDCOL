# iDCOL (RAL 2026, "Collision Detection With Analytical Derivatives of Contact Kinematics")
# C++17 + Eigen core, upstream examples, a replication derivative check, and the
# MATLAB example run through GNU Octave MEX bindings. CPU only.
#
# Build:   docker build --progress=plain -t osrr/gvsrobotics__idcol:demo .
# Demo:    docker run --rm --name osrr_idcol osrr/gvsrobotics__idcol:demo
#          (main example, support/ray tests, Jacobian+sensitivity FD check, 100k-pose ergodic
#           benchmark per shape pair, Octave main.m; prints "[demo] RESULT: PASS|FAIL")
# Options: docker run --rm -e ERGODIC=full osrr/gvsrobotics__idcol:demo   # paper benchmark, 1e6 poses/case
#          docker run --rm -e OCTAVE=0 osrr/gvsrobotics__idcol:demo
#          docker run --rm -v $PWD/out:/out -e IDCOL_PNG=/out/main.png osrr/gvsrobotics__idcol:demo
#          docker run --rm osrr/gvsrobotics__idcol:demo /idcol/build/idcol_scaling
# Note: upstream CMake uses -march=native, so the image is tuned to the build host's CPU.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libeigen3-dev \
        octave octave-dev gnuplot-nox fonts-freefont-otf \
    && rm -rf /var/lib/apt/lists/*

COPY . /idcol
WORKDIR /idcol

ARG JOBS=3
# Upstream examples
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j${JOBS}
# Replication add-ons: derivative check + shortened ergodic copy (t_max 100 -> 10)
RUN cmake -S docker -B build/replication -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build/replication -j${JOBS} \
    && cp build/replication/idcol_check_derivatives build/ \
    && sed 's/bo.t_max = 100.0;/bo.t_max = 10.0;/' examples/ergodic.cpp > build/ergodic_short.cpp \
    && grep -q "bo.t_max = 10.0;" build/ergodic_short.cpp \
    && g++ -std=c++17 -O3 -DNDEBUG -march=native -DEIGEN_NO_DEBUG -DEIGEN_MPL2_ONLY -DEIGEN_DONT_PARALLELIZE \
         -I. -I/usr/include/eigen3 build/ergodic_short.cpp core/idcol_solve.cpp core/idcol_newton.cpp \
         core/idcol_kkt.cpp core/shape_core.cpp core/radial_bounds.cpp -o build/idcol_ergodic_short
# MATLAB MEX bindings compiled with Octave
RUN docker/build_mex_octave.sh /idcol

CMD ["/idcol/docker/run_demo.sh"]
