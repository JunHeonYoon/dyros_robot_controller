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
# the robotpkg tree under /opt/openrobots). Those prefixes are put in front of
# CMAKE_PREFIX_PATH here, and are re-exported in the package config file so
# that downstream users resolve the very same builds.
option(DRC_USE_EXTERNALS
  "Prefer the isolated third-party tree in DRC_EXTERNALS_DIR over system packages" ON)
set(DRC_EXTERNALS_DIR "${PROJECT_SOURCE_DIR}/externals/install"
  CACHE PATH "Root of the isolated third-party install tree created by install.sh")

set(DRC_EXTERNAL_PREFIXES "")
if(DRC_USE_EXTERNALS AND IS_DIRECTORY "${DRC_EXTERNALS_DIR}")
  foreach(_drc_pkg osqp osqp-eigen qpoases eigenpy coal pinocchio)
    if(IS_DIRECTORY "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
      list(APPEND DRC_EXTERNAL_PREFIXES "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
      string(TOUPPER "${_drc_pkg}" _drc_pkg_upper)
      string(REPLACE "-" "_" _drc_pkg_upper "${_drc_pkg_upper}")
      set(DRC_EXT_${_drc_pkg_upper} "${DRC_EXTERNALS_DIR}/${_drc_pkg}")
    endif()
  endforeach()
endif()

if(DRC_EXTERNAL_PREFIXES)
  set(CMAKE_PREFIX_PATH ${DRC_EXTERNAL_PREFIXES} ${CMAKE_PREFIX_PATH})
  message(STATUS "[${PROJECT_NAME}] isolated externals: ${DRC_EXTERNAL_PREFIXES}")
else()
  message(STATUS "[${PROJECT_NAME}] no isolated externals found, using system packages")
endif()

# The subset handed to consumers through the package config. pinocchio and coal
# are deliberately withheld: they are private to this library now, statically
# linked and hidden. Putting their prefixes on a consumer's CMAKE_PREFIX_PATH
# would make its own find_package(pinocchio) resolve to *this* library's copy
# instead of the platform's, which is precisely the mixing that the static link
# and cmake/exports.map exist to prevent. A consumer that wants pinocchio for its
# own code must find the platform's, and is meant to.
set(DRC_EXPORTED_PREFIXES "")
foreach(_drc_prefix IN LISTS DRC_EXTERNAL_PREFIXES)
  if(NOT _drc_prefix MATCHES "/(pinocchio|coal)$")
    list(APPEND DRC_EXPORTED_PREFIXES "${_drc_prefix}")
  endif()
endforeach()

# Embed RPATH so installed .so files find libdyros_robot_controller and the
# isolated dependencies without LD_LIBRARY_PATH
set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib")
foreach(_drc_prefix IN LISTS DRC_EXTERNAL_PREFIXES)
  list(APPEND CMAKE_INSTALL_RPATH "${_drc_prefix}/lib")
endforeach()
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

# Emit DT_RPATH rather than DT_RUNPATH. CMake's default (--enable-new-dtags)
# produces DT_RUNPATH, which the loader consults only AFTER LD_LIBRARY_PATH;
# since libosqp.so / libOsqpEigen.so / libeigenpy.so all have an unversioned
# SONAME, any same-named copy on LD_LIBRARY_PATH (/opt/ros/*/lib, /usr/local/lib,
# /opt/openrobots/lib, ...) would be loaded instead of the one this library was
# linked against. DT_RPATH is searched first and keeps the resolution pinned.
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
# compiled into QPBase only if found. Select at runtime via QPBase::setSolverType
# ("osqp" / "qpoases"). Hint a custom qpOASES build with -DqpOASES_ROOT=/path.

# OSQP / osqp-eigen
find_package(OsqpEigen QUIET)
if(OsqpEigen_FOUND)
  set(DRC_HAVE_OSQP TRUE)
  message(STATUS "dyros_robot_controller: OSQP backend ENABLED (osqp-eigen found)")
else()
  set(DRC_HAVE_OSQP FALSE)
  message(STATUS "dyros_robot_controller: OSQP backend disabled (osqp-eigen not found)")
endif()

# qpOASES: upstream coin-or/qpOASES ships a variable-style CMake package (no
# imported target), so whichever way it is found we normalise it into a
# qpOASES::qpOASES imported target for the link step below.
#
# Search order:
#   1. the isolated tree in externals/install/qpoases, when in use — looked up
#      with NO_DEFAULT_PATH so a package elsewhere on the machine (robotpkg
#      ships one under /opt/openrobots) cannot silently win;
#   2. an explicit -DqpOASES_ROOT (or env), so a known-good PIC/shared build can
#      override a system package;
#   3. a CMake config package anywhere on CMAKE_PREFIX_PATH.
#
# NOTE: qpOASES must be position-independent (-fPIC) or shared to link into this
# shared library — a plain static build will fail at link time.
set(DRC_HAVE_QPOASES FALSE)

if(DEFINED DRC_EXT_QPOASES)
  find_path(QPOASES_INCLUDE_DIR NAMES qpOASES.hpp
    HINTS "${DRC_EXT_QPOASES}/include" NO_DEFAULT_PATH)
  find_library(QPOASES_LIBRARY NAMES qpOASES
    HINTS "${DRC_EXT_QPOASES}/lib" NO_DEFAULT_PATH)
  if(QPOASES_INCLUDE_DIR AND QPOASES_LIBRARY)
    set(DRC_HAVE_QPOASES TRUE)
    message(STATUS "dyros_robot_controller: qpOASES backend ENABLED (externals: ${QPOASES_LIBRARY})")
  endif()
endif()

if(NOT DRC_HAVE_QPOASES AND (qpOASES_ROOT OR DEFINED ENV{qpOASES_ROOT}))
  find_path(QPOASES_INCLUDE_DIR
    NAMES qpOASES.hpp
    HINTS ${qpOASES_ROOT} ENV qpOASES_ROOT
    PATH_SUFFIXES include
    NO_DEFAULT_PATH)
  find_library(QPOASES_LIBRARY
    NAMES qpOASES
    HINTS ${qpOASES_ROOT} ENV qpOASES_ROOT
    PATH_SUFFIXES lib
    NO_DEFAULT_PATH)
  if(QPOASES_INCLUDE_DIR AND QPOASES_LIBRARY)
    set(DRC_HAVE_QPOASES TRUE)
    message(STATUS "dyros_robot_controller: qpOASES backend ENABLED (qpOASES_ROOT: ${QPOASES_LIBRARY})")
  endif()
endif()

if(NOT DRC_HAVE_QPOASES)
  find_package(qpOASES QUIET CONFIG)
  if(qpOASES_FOUND AND qpOASES_LIBRARY AND qpOASES_INCLUDE_DIR)
    set(QPOASES_LIBRARY     ${qpOASES_LIBRARY})
    set(QPOASES_INCLUDE_DIR ${qpOASES_INCLUDE_DIR})
    set(DRC_HAVE_QPOASES TRUE)
    message(STATUS "dyros_robot_controller: qpOASES backend ENABLED (config package: ${QPOASES_LIBRARY})")
  else()
    message(STATUS "dyros_robot_controller: qpOASES backend disabled (qpOASES not found; hint with -DqpOASES_ROOT=...)")
  endif()
endif()

if(DRC_HAVE_QPOASES AND NOT TARGET qpOASES::qpOASES)
  add_library(qpOASES::qpOASES UNKNOWN IMPORTED)
  set_target_properties(qpOASES::qpOASES PROPERTIES
    IMPORTED_LOCATION "${QPOASES_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${QPOASES_INCLUDE_DIR}")
  # a local (non-system) libqpOASES.so must stay resolvable after `make install`
  get_filename_component(DRC_QPOASES_LIBDIR "${QPOASES_LIBRARY}" DIRECTORY)
  list(APPEND CMAKE_INSTALL_RPATH "${DRC_QPOASES_LIBDIR}")
endif()

if(NOT DRC_HAVE_OSQP AND NOT DRC_HAVE_QPOASES)
  message(FATAL_ERROR
    "dyros_robot_controller: no QP backend found. At least one of osqp-eigen or qpOASES "
    "is required. Run ./install.sh to build both into externals/install/, or hint an "
    "existing qpOASES build with -DqpOASES_ROOT=...")
endif()

include_directories(
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  ${eigenpy_INCLUDE_DIRS}
)

include_directories(
  ${PROJECT_SOURCE_DIR}/include
)

# src/ holds pinocchio_impl.h, the internal definition of the pinocchio state
# that the public headers only forward-declare. Build-tree only — it is never
# installed, so consumers never see a pinocchio type.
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
  src/manipulator/QP_ID.cpp
  src/manipulator/QP_IK.cpp
  src/manipulator/HQP_IK.cpp
  src/manipulator/HQP_ID.cpp
  src/mobile_manipulator/QP_ID.cpp
  src/mobile_manipulator/QP_IK.cpp
  src/mobile_manipulator/HQP_IK.cpp
  src/mobile_manipulator/HQP_ID.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# pinocchio (and coal, which it pulls in) are PRIVATE: they are statically linked
# into this library and hidden by the version script below, so they are an
# implementation detail that no consumer compiles, links, or loads. Anything
# public would defeat that — see cmake/exports.map and src/pinocchio_impl.h.
target_link_libraries(${PROJECT_NAME}
  PRIVATE pinocchio::pinocchio
  PUBLIC  Threads::Threads
)

# Wire up whichever QP backends were found. Definitions are PUBLIC because they
# gate members declared in QP_base.h, so every consumer must see the same set.
if(DRC_HAVE_OSQP)
  target_link_libraries(${PROJECT_NAME} PUBLIC OsqpEigen::OsqpEigen)
  target_compile_definitions(${PROJECT_NAME} PUBLIC DRC_USE_OSQP)
endif()
if(DRC_HAVE_QPOASES)
  target_link_libraries(${PROJECT_NAME} PUBLIC qpOASES::qpOASES)
  if(QPOASES_INCLUDE_DIR)
    # BUILD_INTERFACE only: the include dir may live inside the source tree (e.g. a
    # local PIC build under .deps/), which CMake forbids in an exported target.
    # Installed consumers resolve <qpOASES.hpp> from a system include path instead.
    target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${QPOASES_INCLUDE_DIR}>)
  endif()
  target_compile_definitions(${PROJECT_NAME} PUBLIC DRC_USE_QPOASES)
endif()

# PUBLIC, not PRIVATE: executables linking this library pull in libosqp.so /
# libOsqpEigen.so / libeigenpy.so transitively, and those have unversioned
# SONAMEs. With the default DT_RUNPATH a consumer resolves them through
# LD_LIBRARY_PATH first and can pick up a different build (e.g. the osqp 0.6.x in
# /opt/ros/*/lib against an osqp-eigen 1.x header set → undefined symbols at
# startup). Propagating the flag gives consumers DT_RPATH as well.
if(DRC_DTAGS_LINK_OPTION)
  target_link_options(${PROJECT_NAME} PUBLIC ${DRC_DTAGS_LINK_OPTION})
endif()

# Record the isolated tree in the RPATH of every consumer.
#
# pinocchio/coal/osqp/qpOASES are linked PUBLIC, so a consumer gets its own
# DT_NEEDED entries for them (libpinocchio_parsers.so.4.1.0, libcoal.so.3.0.4,
# ...). CMake gives the consumer a build-tree RPATH that resolves those, but
# strips it again when the consumer installs its own targets, and most build
# systems — colcon/ament among them — leave CMAKE_INSTALL_RPATH empty. The
# installed consumer then has no RPATH at all and fails at load time with
#     libpinocchio_parsers.so.4.1.0: cannot open shared object file
# which for a dlopen()'ed plugin (e.g. a ros2_control controller) surfaces only
# at runtime.
#
# Explicit -Wl,-rpath entries carried on the INTERFACE survive that stripping,
# so consumers resolve the isolated tree without needing LD_LIBRARY_PATH.
if(UNIX AND NOT APPLE)
  set(DRC_INTERFACE_RPATHS "${CMAKE_INSTALL_PREFIX}/lib")
  foreach(_drc_prefix IN LISTS DRC_EXPORTED_PREFIXES)   # pinocchio/coal are static; nothing to find at runtime
    list(APPEND DRC_INTERFACE_RPATHS "${_drc_prefix}/lib")
  endforeach()
  if(DRC_HAVE_QPOASES AND DRC_QPOASES_LIBDIR)
    list(APPEND DRC_INTERFACE_RPATHS "${DRC_QPOASES_LIBDIR}")
  endif()
  list(REMOVE_DUPLICATES DRC_INTERFACE_RPATHS)

  foreach(_drc_rpath IN LISTS DRC_INTERFACE_RPATHS)
    target_link_options(${PROJECT_NAME} INTERFACE "LINKER:-rpath,${_drc_rpath}")
  endforeach()
  message(STATUS "[${PROJECT_NAME}] consumer RPATH: ${DRC_INTERFACE_RPATHS}")
endif()

# ── Keep the statically linked dependencies invisible ────────────────────────
#
# pinocchio and coal are linked in statically, which by itself would re-export
# every one of their symbols from this library. The version script exports only
# drc::* and makes everything else local, so no pinocchio symbol is visible to —
# or interposable by — the rest of the process. --exclude-libs is the same idea
# applied to the archives directly, and covers the case where a build lands a
# symbol the script's pattern would otherwise have let through.
#
# Without this, a process holding a second pinocchio (ROS ships one) resolves
# each mangled name to whichever object loaded first, so calls cross between two
# builds whose pinocchio::Model layouts differ — heap corruption, no diagnostic.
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

target_link_libraries(${PROJECT_NAME}_cpp_wrapper PUBLIC
  ${PROJECT_NAME}
  Boost::python${Python3_VERSION_MAJOR}${Python3_VERSION_MINOR}
  Python3::Module
  eigenpy::eigenpy
)

target_include_directories(${PROJECT_NAME}_cpp_wrapper PUBLIC
  ${Python3_INCLUDE_DIRS}
)

set_target_properties(${PROJECT_NAME}_cpp_wrapper PROPERTIES
  PREFIX ""
  SUFFIX ".so"
)

if(DRC_DTAGS_LINK_OPTION)
  target_link_options(${PROJECT_NAME}_cpp_wrapper PRIVATE ${DRC_DTAGS_LINK_OPTION})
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
