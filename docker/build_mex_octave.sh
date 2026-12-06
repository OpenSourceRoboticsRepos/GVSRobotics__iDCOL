#!/bin/bash
# Builds the four MEX bindings with Octave's mkoctfile (upstream build_mex.m relies on
# MATLAB-only mex.getCompilerConfigurations). Output: <root>/mex/*.mex
set -e
ROOT=${1:-/idcol}
cd "$ROOT"
C="core"
FL="-O2 -std=c++17"
export CXXFLAGS="$FL"
mk() { out=$1; shift; mkoctfile --mex -I"$ROOT/docker/octave_shim" -I"$ROOT" -I/usr/include/eigen3 -o "mex/$out" "$@"; }
mk idcol_solve_mex.mex   mex/idcol_solve_mex.cpp $C/shape_core.cpp $C/idcol_kkt.cpp $C/idcol_newton.cpp $C/idcol_solve.cpp
mk idcol_kkt_mex.mex     mex/idcol_kkt_mex.cpp   $C/shape_core.cpp $C/idcol_kkt.cpp
mk shape_core_mex.mex    mex/shape_core_mex.cpp  $C/shape_core.cpp
mk radial_bounds_mex.mex mex/radial_bounds_mex.cpp $C/shape_core.cpp $C/radial_bounds.cpp
rm -f *.o mex/*.o core/*.o
echo "[iDCOL] Octave MEX build complete"; ls -la mex/*.mex
