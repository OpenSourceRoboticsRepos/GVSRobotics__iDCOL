# Builds the replication add-on docker/check_derivatives.cpp against the upstream core.
cmake_minimum_required(VERSION 3.16)
project(idcol_replication LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Eigen3 REQUIRED NO_MODULE)
set(ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
add_executable(idcol_check_derivatives check_derivatives.cpp
    ${ROOT}/core/idcol_solve.cpp ${ROOT}/core/idcol_newton.cpp ${ROOT}/core/idcol_kkt.cpp
    ${ROOT}/core/shape_core.cpp ${ROOT}/core/radial_bounds.cpp)
target_include_directories(idcol_check_derivatives PRIVATE ${ROOT})
target_link_libraries(idcol_check_derivatives PRIVATE Eigen3::Eigen)
target_compile_options(idcol_check_derivatives PRIVATE -O2)
