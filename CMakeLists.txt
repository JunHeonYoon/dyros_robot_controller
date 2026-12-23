# Copyright 2026 Electronics and Telecommunications Research Institute (ETRI)
#
# Developed by Yoon Junheon at the Dynamic Robotic Systems Laboratory (DYROS),
# Seoul National University, under a research agreement with ETRI.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.14)
project(dyros_robot_controller LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-O3)

# ── Isolated third-party tree (produced by ./install.sh) ─────────────────────
# install.sh builds each dependency into externals/install/<pkg> so that this
# project never links against the copies already present on the machine (e.g.
# the robotpkg tree under /opt/openrobots). Those prefixes go in front of
# CMAKE_PREFIX_PATH here.
#
# The tree is required, not preferred, and there is no "use the system packages"
# mode to fall back to. Every one of these libraries is linked in statically and
# hidden behind cmake/exports.map, which only works because install.sh built it
# as a PIC static archive: the shared copies a package manager ships cannot be
# hidden, and linking one would put it straight back onto every consumer's
# DT_NEEDED list — the collision this whole arrangement exists to prevent. A
# missing tree is therefore an error, not a reason to quietly build something
# that leaks its dependencies.
set(DRC_EXTERNALS_DIR "${PROJECT_SOURCE_DIR}/externals/install"
  CACHE PATH "Root of the isolated third-party install tree created by install.sh")

if(NOT IS_DIRECTORY "${DRC_EXTERNALS_DIR}")
  message(FATAL_ERROR
    "dyros_robot_controller: no isolated third-party tree at ${DRC_EXTERNALS_DIR}. "
    "Run ./install.sh to build one, or point -DDRC_EXTERNALS_DIR=<dir> at an existing tree.")
endif()

set(DRC_EXTERNAL_PREFIXES "")
foreach(_drc_pkg osqp osqp-eigen qpoases daqp eigenpy coal urdfdom_headers urdfdom pinocchio)
  if(IS_DIRECTORY "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
    list(APPEND DRC_EXTERNAL_PREFIXES "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
    string(TOUPPER "${_drc_pkg}" _drc_pkg_upper)
    string(REPLACE "-" "_" _drc_pkg_upper "${_drc_pkg_upper}")
    set(DRC_EXT_${_drc_pkg_upper} "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
  endif()
endforeach()

# pinocchio, coal, eigenpy, urdfdom and urdfdom_headers are not optional.
# Without this check the find_package(... REQUIRED) calls below would wander
# off and resolve them against the platform's copies, which is exactly the
# outcome being avoided -- urdfdom_headers in particular: Pinocchio's own
# private copy was built against this project's vendored, capsule-capable
# urdfdom_headers, but a *consumer's* URDF model still goes through
# pinocchio::urdf::buildModel() here in this project's own sources, and the
# platform's urdfdom_headers (ROS ships one, well below the >= 2.1.0 that
# Pinocchio's parser needs for the <capsule> geometry element) would silently
# take over if it were ever allowed to resolve first.
# (The two QP backends are checked separately: either one alone will do.)
foreach(_drc_pkg pinocchio coal eigenpy urdfdom_headers urdfdom)
  if(NOT IS_DIRECTORY "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
    message(FATAL_ERROR
      "dyros_robot_controller: ${_drc_pkg} is missing from ${DRC_EXTERNALS_DIR}. "
      "Re-run ./install.sh to build it.")
  endif()
endforeach()

set(CMAKE_PREFIX_PATH ${DRC_EXTERNAL_PREFIXES} ${CMAKE_PREFIX_PATH})
message(STATUS "[${PROJECT_NAME}] isolated externals: ${DRC_EXTERNAL_PREFIXES}")

# Nothing from DRC_EXTERNAL_PREFIXES is handed to consumers.
#
# Every one of these packages is private to this library: linked in statically,
# hidden by cmake/exports.map, and absent from the installed headers. Putting a
# prefix on a consumer's CMAKE_PREFIX_PATH would make its own find_package()
# resolve to *this* library's copy instead of the platform's, which is precisely
# the mixing that the static link and the version script exist to prevent. A
# consumer that wants pinocchio, osqp, qpOASES or eigenpy for its own code must
# find the platform's, and is meant to.

# Embed RPATH so the installed .so files find libdyros_robot_controller without
# LD_LIBRARY_PATH. The externals' lib directories are listed as well only to
# cover a tree that still holds a shared build of something — one made before
# these were switched to static archives. In a current tree they are all static,
# so nothing looks there at runtime.
set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
foreach(_drc_prefix IN LISTS DRC_EXTERNAL_PREFIXES)
  list(APPEND CMAKE_INSTALL_RPATH "${_drc_prefix}/lib")
endforeach()
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# Emit DT_RPATH rather than DT_RUNPATH. CMake's default (--enable-new-dtags)
# produces DT_RUNPATH, which the loader consults only AFTER LD_LIBRARY_PATH; any
# same-named copy of a dependency on LD_LIBRARY_PATH (/opt/ros/*/lib,
# /usr/local/lib, /opt/openrobots/lib, ...) would then be loaded instead of the
# one this library was linked against. DT_RPATH is searched first and keeps the
# resolution pinned.
if(UNIX AND NOT APPLE)
  set(DRC_DTAGS_LINK_OPTION "LINKER:--disable-new-dtags")
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(Boost   REQUIRED COMPONENTS python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR})
find_package(eigenpy REQUIRED)
find_package(Eigen3  REQUIRED)
# Must precede find_package(pinocchio): pinocchio pulls in coal, whose static
# export names assimp::assimp without finding it. See the file for details.
include(${PROJECT_SOURCE_DIR}/cmake/externals-fixups.cmake)
find_package(pinocchio REQUIRED)
find_package(Threads REQUIRED)  # backup-CBF rollout worker thread

# ── QP solver backends (at least one is required) ────────────────────────────
# Both OSQP (via osqp-eigen) and qpOASES are optional and auto-detected: each is
# compiled into QPBase if the isolated tree holds it. Select at runtime via
# QPBase::setSolverType("osqp" / "qpoases"), and ask QP::isSolverAvailable()
# which ones this build ended up with.
#
# Both are looked up in externals/install only. A copy found anywhere else would
# be a shared library this build cannot hide, so there is deliberately no path
# to one — not a system package, not a -D<pkg>_ROOT hint.

# OSQP / osqp-eigen
if(DEFINED DRC_EXT_OSQP_EIGEN)
  find_package(OsqpEigen QUIET PATHS "${DRC_EXT_OSQP_EIGEN}" NO_DEFAULT_PATH)
endif()
if(OsqpEigen_FOUND)
  set(DRC_HAVE_OSQP TRUE)
  message(STATUS "dyros_robot_controller: OSQP backend ENABLED (${DRC_EXT_OSQP_EIGEN})")
else()
  set(DRC_HAVE_OSQP FALSE)
  message(STATUS "dyros_robot_controller: OSQP backend disabled (osqp-eigen not in ${DRC_EXTERNALS_DIR})")
endif()

# qpOASES: upstream coin-or/qpOASES ships a variable-style CMake package (no
# imported target), so it is looked up by hand and normalised into a
# qpOASES::qpOASES imported target for the link step below.
#
# NOTE: qpOASES must be position-independent to link into this shared library;
# install.sh configures the whole tree with CMAKE_POSITION_INDEPENDENT_CODE=ON.
set(DRC_HAVE_QPOASES FALSE)

# A cached path that no longer exists is a leftover from an earlier configure —
# most likely the libqpOASES.so an older externals tree installed, now replaced
# by the archive. find_library would keep serving the stale value, so drop it.
if(QPOASES_LIBRARY AND NOT EXISTS "${QPOASES_LIBRARY}")
  unset(QPOASES_LIBRARY CACHE)
endif()

if(DEFINED DRC_EXT_QPOASES)
  find_path(QPOASES_INCLUDE_DIR NAMES qpOASES.hpp
    HINTS "${DRC_EXT_QPOASES}/include" NO_DEFAULT_PATH)
  # Look for the archive first. install.sh builds qpOASES static so it can be
  # hidden inside this library; if a shared one is all that is there (an older
  # externals tree) the link still works, but libqpOASES.so.3.2 ends up as a
  # DT_NEEDED entry of every consumer, which is what this build is avoiding.
  set(_drc_lib_suffixes "${CMAKE_FIND_LIBRARY_SUFFIXES}")
  set(CMAKE_FIND_LIBRARY_SUFFIXES ".a" "${_drc_lib_suffixes}")
  find_library(QPOASES_LIBRARY NAMES qpOASES
    HINTS "${DRC_EXT_QPOASES}/lib" NO_DEFAULT_PATH)
  set(CMAKE_FIND_LIBRARY_SUFFIXES "${_drc_lib_suffixes}")
  if(QPOASES_INCLUDE_DIR AND QPOASES_LIBRARY)
    set(DRC_HAVE_QPOASES TRUE)
    message(STATUS "dyros_robot_controller: qpOASES backend ENABLED (${QPOASES_LIBRARY})")
    if(NOT QPOASES_LIBRARY MATCHES "\\.a$")
      message(WARNING
        "dyros_robot_controller: ${QPOASES_LIBRARY} is a shared library, so qpOASES "
        "cannot be hidden inside this one and stays visible to consumers. Re-run "
        "./install.sh to rebuild it as a static archive.")
    endif()
  endif()
endif()

if(NOT DRC_HAVE_QPOASES)
  message(STATUS "dyros_robot_controller: qpOASES backend disabled (qpOASES not in ${DRC_EXTERNALS_DIR})")
endif()

if(DRC_HAVE_QPOASES AND NOT TARGET qpOASES::qpOASES)
  add_library(qpOASES::qpOASES UNKNOWN IMPORTED)
  set_target_properties(qpOASES::qpOASES PROPERTIES
    IMPORTED_LOCATION "${QPOASES_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${QPOASES_INCLUDE_DIR}")
  # Only matters for the shared-library case warned about above; an archive
  # leaves nothing to resolve after `make install`.
  get_filename_component(DRC_QPOASES_LIBDIR "${QPOASES_LIBRARY}" DIRECTORY)
  list(APPEND CMAKE_INSTALL_RPATH "${DRC_QPOASES_LIBDIR}")
endif()

# DAQP (dual active-set, Arnstrom, Bemporad and Axehill, IEEE TAC 2022): optional, static and
# position-independent like qpOASES, looked up in externals/install only.
set(DRC_HAVE_DAQP FALSE)
if(DEFINED DRC_EXT_DAQP)
  find_path(DAQP_INCLUDE_DIR NAMES daqp/api.h HINTS "${DRC_EXT_DAQP}/include" NO_DEFAULT_PATH)
  find_library(DAQP_LIBRARY NAMES daqpstat HINTS "${DRC_EXT_DAQP}/lib" NO_DEFAULT_PATH)
  if(DAQP_INCLUDE_DIR AND DAQP_LIBRARY)
    set(DRC_HAVE_DAQP TRUE)
    message(STATUS "dyros_robot_controller: DAQP backend ENABLED (${DAQP_LIBRARY})")
  endif()
endif()
if(NOT DRC_HAVE_DAQP)
  message(STATUS "dyros_robot_controller: DAQP backend disabled (daqp not in ${DRC_EXTERNALS_DIR})")
endif()

if(NOT DRC_HAVE_OSQP AND NOT DRC_HAVE_QPOASES)
  message(FATAL_ERROR
    "dyros_robot_controller: no QP backend in ${DRC_EXTERNALS_DIR}. At least one of "
    "osqp-eigen or qpOASES is required. Re-run ./install.sh to build both.")
endif()

include_directories(
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

include_directories(
  ${PROJECT_SOURCE_DIR}/include
)

# src/ holds the internal headers the public ones only forward-declare or hide
# behind an abstract interface: pinocchio_impl.h for the pinocchio state, and
# qp/{osqp,qpoases,daqp}_backend.h for the solver backends. Build-tree only —
# none of them is installed, so consumers never see a pinocchio, OsqpEigen,
# qpOASES or DAQP type.
include_directories(
  ${PROJECT_SOURCE_DIR}/src
)

add_library(${PROJECT_NAME} SHARED
  src/mobile/robot_controller.cpp
  src/mobile/robot_data.cpp
  src/manipulator/robot_controller.cpp
  src/manipulator/robot_data.cpp
  src/mobile_manipulator/robot_controller.cpp
  src/mobile_manipulator/robot_data.cpp
)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "12")
  # Workaround for sporadic GCC 11 ICE in manipulator/robot_controller.cpp at -O3.
  set_source_files_properties(
    src/manipulator/robot_controller.cpp
    PROPERTIES COMPILE_OPTIONS "-O2;-fno-tree-vectorize"
  )
endif()

target_sources(${PROJECT_NAME} PRIVATE
  src/qp/backend.cpp
  src/manipulator/QP_ID.cpp
  src/manipulator/QP_IK.cpp
  src/manipulator/HQP_IK.cpp
  src/manipulator/HQP_ID.cpp
  src/manipulator/NRIC.cpp
  src/manipulator/backup_cbf.cpp
  src/mobile_manipulator/QP_ID.cpp
  src/mobile_manipulator/QP_IK.cpp
  src/mobile_manipulator/HQP_IK.cpp
  src/mobile_manipulator/HQP_ID.cpp
  src/mobile_manipulator/backup_cbf.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Every third-party dependency is PRIVATE: each is statically linked into this
# library and hidden by the version script below, so they are implementation
# details that no consumer compiles, links, or loads. Anything public would
# defeat that — see cmake/exports.map, src/pinocchio_impl.h and src/qp/.
#
# Eigen3 is the one genuine PUBLIC dependency: <Eigen/Dense> and
# <unsupported/Eigen/MatrixFunctions> are in the installed headers, and Eigen
# types appear in every signature. It used to reach consumers by accident, as an
# INTERFACE dependency of the PUBLIC OsqpEigen::OsqpEigen; with the QP backends
# private it has to be named here or a consumer's compile fails on Eigen/Dense.
# Being header-only and normally system-wide, it raises none of the ABI concerns
# that the other dependencies do.
target_link_libraries(${PROJECT_NAME}
  PRIVATE pinocchio::pinocchio
  PUBLIC  Eigen3::Eigen Threads::Threads
)

# Wire up whichever QP backends were found.
#
# DRC_USE_OSQP / DRC_USE_QPOASES are PRIVATE. They used to be PUBLIC because they
# gated members declared in QP_base.h; that header now reaches both backends
# through QP::makeSolverBackend(), which is compiled here, so which solvers exist
# is settled inside this library and a consumer neither knows nor needs to know.
# Ask QP::isSolverAvailable() at runtime instead.
if(DRC_HAVE_OSQP)
  target_link_libraries(${PROJECT_NAME} PRIVATE OsqpEigen::OsqpEigen)
  target_compile_definitions(${PROJECT_NAME} PRIVATE DRC_USE_OSQP)
endif()
if(DRC_HAVE_QPOASES)
  target_link_libraries(${PROJECT_NAME} PRIVATE qpOASES::qpOASES)
  if(QPOASES_INCLUDE_DIR)
    target_include_directories(${PROJECT_NAME} PRIVATE ${QPOASES_INCLUDE_DIR})
  endif()
  target_compile_definitions(${PROJECT_NAME} PRIVATE DRC_USE_QPOASES)
endif()
if(DRC_HAVE_DAQP)
  target_link_libraries(${PROJECT_NAME} PRIVATE ${DAQP_LIBRARY})
  target_include_directories(${PROJECT_NAME} PRIVATE ${DAQP_INCLUDE_DIR})
  target_compile_definitions(${PROJECT_NAME} PRIVATE DRC_USE_DAQP)
endif()

# PUBLIC so that the INTERFACE rpath below reaches a consumer as DT_RPATH rather
# than DT_RUNPATH: DT_RUNPATH applies only to the object that carries it and is
# consulted after LD_LIBRARY_PATH, so a dlopen()'ed plugin linked against this
# library could fail to resolve it. DT_RPATH is searched first and propagates
# down the dependency chain.
if(DRC_DTAGS_LINK_OPTION)
  target_link_options(${PROJECT_NAME} PUBLIC ${DRC_DTAGS_LINK_OPTION})
endif()

# Record this library's own install prefix in the RPATH of every consumer.
#
# CMake gives a consumer a build-tree RPATH that resolves
# libdyros_robot_controller.so, but strips it again when the consumer installs
# its own targets, and most build systems — colcon/ament among them — leave
# CMAKE_INSTALL_RPATH empty. The installed consumer then has no RPATH at all and
# fails at load time with
#     libdyros_robot_controller.so: cannot open shared object file
# which for a dlopen()'ed plugin (e.g. a ros2_control controller) surfaces only
# at runtime. An explicit -Wl,-rpath carried on the INTERFACE survives that
# stripping.
#
# Only this prefix: the third-party libraries are all statically linked and
# private, so a consumer has no DT_NEEDED entry for any of them and nothing to
# find. Naming externals/install/* here would instead put a second osqp or
# eigenpy ahead of the consumer's own on its library search path.
if(UNIX AND NOT APPLE)
  set(DRC_INTERFACE_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
  target_link_options(${PROJECT_NAME} INTERFACE "LINKER:-rpath,${DRC_INTERFACE_RPATH}")
  message(STATUS "[${PROJECT_NAME}] consumer RPATH: ${DRC_INTERFACE_RPATH}")
endif()

# ── Keep the statically linked dependencies invisible ────────────────────────
#
# pinocchio, coal, osqp, osqp-eigen, qpOASES and DAQP are linked in statically, which
# by itself would re-export every one of their symbols from this library. The
# version script exports only drc::* and makes everything else local, so none of
# their symbols is visible to — or interposable by — the rest of the process.
# --exclude-libs is the same idea applied to the archives directly, and covers
# the case where a build lands a symbol the script's pattern would otherwise
# have let through.
#
# Without this, a process holding a second pinocchio (ROS ships one) or a second
# osqp (so does ROS, through osqp-vendor) resolves each mangled name to whichever
# object loaded first, so calls cross between two builds whose pinocchio::Model
# or OSQPSolver layouts differ — heap corruption, no diagnostic.
#
# It applies to this library only: the Python module below must keep its
# PyInit_* symbol exported, which the script would hide.
if(UNIX AND NOT APPLE)
  set(DRC_EXPORTS_MAP "${PROJECT_SOURCE_DIR}/cmake/exports.map")
  target_link_options(${PROJECT_NAME} PRIVATE
    "LINKER:--version-script=${DRC_EXPORTS_MAP}"
    "LINKER:--exclude-libs,ALL")
  set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS "${DRC_EXPORTS_MAP}")
endif()

add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

add_library(${PROJECT_NAME}_cpp_wrapper MODULE
  src/bindings.cpp
)

# eigenpy is PRIVATE and reaches no further than this module. Nothing links a
# Python extension module, so there is no interface to speak of; the include
# directories it carries stay out of libdyros_robot_controller's build too, which
# is why they are no longer in the global include_directories() above.
target_link_libraries(${PROJECT_NAME}_cpp_wrapper PRIVATE
  ${PROJECT_NAME}
  Boost::python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR}
  Python3::Module
  eigenpy::eigenpy
)

target_include_directories(${PROJECT_NAME}_cpp_wrapper PRIVATE
  ${Python3_INCLUDE_DIRS}
)

set_target_properties(${PROJECT_NAME}_cpp_wrapper PROPERTIES
  PREFIX ""
  SUFFIX ".so"
)

if(DRC_DTAGS_LINK_OPTION)
  target_link_options(${PROJECT_NAME}_cpp_wrapper PRIVATE ${DRC_DTAGS_LINK_OPTION})
endif()

# Hide the statically linked eigenpy, the same way the version script hides
# pinocchio and the QP solvers from the library above.
#
# --exclude-libs rather than a version script: an extension module must export
# PyInit_*, and — less obviously — must keep default visibility on the typeinfo
# for the types it registers with Boost.Python. The converter registry lives in
# the shared libboost_python and is keyed by std::type_info, whose comparison
# falls back to pointer identity for symbols the linker was told to merge; make
# them local and eigenpy's own check_registration<Eigen::MatrixXd>() stops
# recognising a registration made by another eigenpy in the process, so both
# register and the loser's converters are silently dropped.
#
# --exclude-libs localises exactly what comes out of libeigenpy.a, which is all
# of eigenpy's non-template surface, and leaves that typeinfo alone.
if(UNIX AND NOT APPLE)
  target_link_options(${PROJECT_NAME}_cpp_wrapper PRIVATE "LINKER:--exclude-libs,ALL")
endif()

# ── Install targets ──────────────────────────────────────────────────────────

install(
  TARGETS ${PROJECT_NAME}
  EXPORT dyros_robot_controllerTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  DIRECTORY include/
  DESTINATION include
  FILES_MATCHING PATTERN "*.h"
)

install(
  FILES LICENSE NOTICE
  DESTINATION share/${PROJECT_NAME}
)

# Python wrapper → site-packages (importable) AND lib (for ldconfig)
set(PYTHON_INSTALL_DIR "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")

install(TARGETS ${PROJECT_NAME}_cpp_wrapper
  LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}
)

install(TARGETS ${PROJECT_NAME}_cpp_wrapper
  LIBRARY DESTINATION lib
)

# drc Python package
install(DIRECTORY drc/
  DESTINATION ${PYTHON_INSTALL_DIR}/drc
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc"       EXCLUDE
)

# ── CMake package config (enables find_package(dyros_robot_controller)) ──────

include(CMakePackageConfigHelpers)

configure_package_config_file(
  cmake/dyros_robot_controllerConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/dyros_robot_controllerConfig.cmake
  INSTALL_DESTINATION .
)

install(EXPORT dyros_robot_controllerTargets
  NAMESPACE ${PROJECT_NAME}::
  FILE dyros_robot_controllerTargets.cmake
  DESTINATION lib/cmake/${PROJECT_NAME}
)

install(FILES ${CMAKE_CURRENT_BINARY_DIR}/dyros_robot_controllerConfig.cmake
  DESTINATION .
)

# ── Uninstall target ──────────────────────────────────────────────────────────
add_custom_target(uninstall
  COMMAND xargs rm -f < ${CMAKE_CURRENT_BINARY_DIR}/install_manifest.txt
  COMMENT "Uninstalling..."
)
