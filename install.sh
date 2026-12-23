#!/usr/bin/env bash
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
#
# ==============================================================================
#  Self-contained installer for dyros_robot_controller.
#
#  Layout produced by this script (nothing outside the repo is modified,
#  except for the export block appended to ~/.bashrc):
#
#    externals/<pkg>/           git checkout of a third-party dependency
#    externals/<pkg>/build/     its out-of-source build tree
#    externals/install/<pkg>/   its private install prefix
#    build/                     build tree of this project
#    install/                   install prefix of this project
#
#  The third-party libraries are installed into per-package prefixes so that
#  they never shadow — and are never shadowed by — the copies already present
#  on the machine (e.g. the robotpkg tree under /opt/openrobots).
# ==============================================================================

set -euo pipefail

# ------------------------------------------------------------------------------
#  Dependency versions
# ------------------------------------------------------------------------------
#  Pin each dependency to a git tag / branch / commit.
#  An EMPTY value means "clone the default branch at its current HEAD", which is
#  reproducible only for as long as upstream does not move. Fill these in.
#
#  NOTE on the osqp / osqp-eigen pair: their versions are coupled.
#    osqp-eigen >= 0.9.0  requires  osqp >= 1.0.0
#    osqp-eigen <= 0.8.1  requires  osqp 0.6.x
#  Mixing the two families produces link errors, so set them together.
#
#  NOTE on qpOASES: upstream only ever tagged 'releases/3.x.y' and has not cut a
#  release since 3.2.2, so it is pinned to a commit instead.
#
#  NOTE on DAQP: the default QP solver. It is optional for the build: without it
#  the library falls back to qpOASES or OSQP (see setSolverType in qp/QP_base.h).
#
#  NOTE on urdfdom / urdfdom_headers: vendored here rather than left to apt
#  because distro packages lag far behind. Pinocchio's URDF parser only
#  recognizes the <capsule> collision geometry element when built against
#  urdfdom_headers >= 2.1.0 (PINOCCHIO_URDFDOM_HEADERS_VERSION_AT_LEAST(2, 1, 0)
#  in its src/parsers/urdf/geometry.cpp), and urdfdom itself hard-requires
#  urdfdom_headers >= 3.0.0. Ubuntu 22.04's apt urdfdom_headers is 1.0.5, so a
#  robot model using <capsule> geometry would silently lose it if Pinocchio
#  fell back to the system copy.
# ------------------------------------------------------------------------------
OSQP_VERSION="v1.0.0"
OSQP_EIGEN_VERSION="v0.11.2"
QPOASES_VERSION="9e40af7d170f440b7887fc4f9cf162f3f3ae24e8"
DAQP_VERSION="v0.10.0"
EIGENPY_VERSION="v3.13.0"
COAL_VERSION="v3.0.4"
URDFDOM_HEADERS_VERSION="3.0.0"
URDFDOM_VERSION="6.0.0"
PINOCCHIO_VERSION="v4.1.0"

OSQP_REPO="https://github.com/osqp/osqp.git"
OSQP_EIGEN_REPO="https://github.com/robotology/osqp-eigen.git"
QPOASES_REPO="https://github.com/coin-or/qpOASES.git"
DAQP_REPO="https://github.com/darnstrom/daqp.git"
EIGENPY_REPO="https://github.com/stack-of-tasks/eigenpy.git"
COAL_REPO="https://github.com/coal-library/coal.git"
URDFDOM_HEADERS_REPO="https://github.com/ros/urdfdom_headers.git"
URDFDOM_REPO="https://github.com/ros/urdfdom.git"
PINOCCHIO_REPO="https://github.com/stack-of-tasks/pinocchio.git"

# Build order matters: osqp before osqp-eigen, urdfdom_headers before urdfdom,
# coal and urdfdom before pinocchio (which needs both).
EXTERNAL_PACKAGES=(osqp osqp-eigen qpoases daqp eigenpy coal urdfdom_headers urdfdom pinocchio)

# ------------------------------------------------------------------------------
#  Paths and defaults
# ------------------------------------------------------------------------------
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXTERNALS_DIR="${REPO_DIR}/externals"
EXTERNALS_INSTALL_DIR="${EXTERNALS_DIR}/install"
BUILD_DIR="${REPO_DIR}/build"
INSTALL_DIR="${REPO_DIR}/install"
BASHRC="${HOME}/.bashrc"

JOBS="$(nproc)"
BUILD_TYPE="Release"
DO_CLEAN=0
DO_EXTERNALS=1
DO_PROJECT=1
DO_BASHRC=1
DO_APT=0
FORCE_CLONE=0
EXPORT_EXTERNALS_CMAKE_PATH=0

PYTHON_BIN="${PYTHON_BIN:-python3}"

# ------------------------------------------------------------------------------
#  Logging
# ------------------------------------------------------------------------------
if [[ -t 1 ]]; then
    C_RESET=$'\033[0m'; C_BLUE=$'\033[1;34m'; C_GREEN=$'\033[1;32m'
    C_YELLOW=$'\033[1;33m'; C_RED=$'\033[1;31m'; C_DIM=$'\033[2m'
else
    C_RESET=""; C_BLUE=""; C_GREEN=""; C_YELLOW=""; C_RED=""; C_DIM=""
fi

log()   { printf '%s==>%s %s\n'   "${C_BLUE}"   "${C_RESET}" "$*"; }
step()  { printf '\n%s=== %s ===%s\n' "${C_GREEN}" "$*" "${C_RESET}"; }
info()  { printf '    %s%s%s\n'   "${C_DIM}"    "$*" "${C_RESET}"; }
warn()  { printf '%s[warn]%s %s\n' "${C_YELLOW}" "${C_RESET}" "$*" >&2; }
die()   { printf '%s[error]%s %s\n' "${C_RED}"   "${C_RESET}" "$*" >&2; exit 1; }

usage() {
    cat <<EOF
Usage: ./install.sh [options]

Builds every third-party dependency into an isolated prefix under
externals/install/, then builds and installs dyros_robot_controller into
install/, and finally appends the required exports to ~/.bashrc.

Options:
  -j, --jobs N              Parallel compile jobs (default: $(nproc))
      --debug               Build everything with CMAKE_BUILD_TYPE=Debug
      --clean               Remove all build trees and install prefixes first
      --force-clone         Re-clone the external sources from scratch
      --skip-externals      Do not touch externals/, only build this project
      --only-externals      Build the dependencies, skip this project
      --no-bashrc           Do not modify ~/.bashrc
      --install-system-deps Run 'sudo apt-get install' for missing apt packages
      --export-externals-cmake-path
                            Also put externals/install/* on the global
                            CMAKE_PREFIX_PATH in ~/.bashrc. Off by default
                            because it would shadow the system pinocchio, osqp
                            and eigenpy for every unrelated CMake project on
                            this machine. Nothing needs it: these builds are
                            private to this library, and the exported
                            dyros_robot_controllerConfig.cmake deliberately
                            keeps them off a consumer's search path.
  -h, --help                Show this message

Dependency versions are pinned at the top of this file.
EOF
}

# ------------------------------------------------------------------------------
#  Argument parsing
# ------------------------------------------------------------------------------
while [[ $# -gt 0 ]]; do
    case "$1" in
        -j|--jobs)              JOBS="${2:?--jobs needs a value}"; shift 2 ;;
        --jobs=*)               JOBS="${1#*=}"; shift ;;
        --debug)                BUILD_TYPE="Debug"; shift ;;
        --clean)                DO_CLEAN=1; shift ;;
        --force-clone)          FORCE_CLONE=1; shift ;;
        --skip-externals)       DO_EXTERNALS=0; shift ;;
        --only-externals)       DO_PROJECT=0; DO_BASHRC=0; shift ;;
        --no-bashrc)            DO_BASHRC=0; shift ;;
        --install-system-deps)  DO_APT=1; shift ;;
        --export-externals-cmake-path) EXPORT_EXTERNALS_CMAKE_PATH=1; shift ;;
        -h|--help)              usage; exit 0 ;;
        *)                      usage; die "unknown option: $1" ;;
    esac
done

# ------------------------------------------------------------------------------
#  Prerequisites
# ------------------------------------------------------------------------------
APT_PACKAGES=(
    build-essential
    cmake
    git
    pkg-config
    libeigen3-dev
    libboost-dev
    libboost-filesystem-dev
    libboost-serialization-dev
    libboost-system-dev
    libboost-python-dev
    libtinyxml2-dev
    libconsole-bridge-dev
    libassimp-dev
    python3-dev
    python3-numpy
)

check_system_deps() {
    step "Checking system packages"

    for tool in git cmake make "${PYTHON_BIN}"; do
        command -v "${tool}" >/dev/null 2>&1 || die "'${tool}' not found in PATH"
    done

    local missing=()
    if command -v dpkg-query >/dev/null 2>&1; then
        local pkg
        for pkg in "${APT_PACKAGES[@]}"; do
            if ! dpkg-query -W -f='${Status}' "${pkg}" 2>/dev/null | grep -q "ok installed"; then
                missing+=("${pkg}")
            fi
        done
    else
        warn "dpkg-query unavailable; skipping the apt package check"
    fi

    if [[ ${#missing[@]} -gt 0 ]]; then
        if [[ ${DO_APT} -eq 1 ]]; then
            log "Installing missing apt packages: ${missing[*]}"
            sudo apt-get update
            sudo apt-get install -y "${missing[@]}"
        else
            printf '\n'
            warn "Missing apt packages required to build the dependencies:"
            printf '\n    sudo apt-get install -y %s\n\n' "${missing[*]}"
            die "install them, or re-run this script with --install-system-deps"
        fi
    else
        info "all required apt packages are present"
    fi
}

# eigenpy is built into externals/install/eigenpy. Confirm it is really there
# before configuring this project, so the failure mode is a clear message rather
# than a silent fallback onto another eigenpy on the machine.
check_eigenpy() {
    if compgen -G "${EXTERNALS_INSTALL_DIR}/eigenpy/lib/cmake/eigenpy/eigenpyConfig.cmake" >/dev/null; then
        info "eigenpy found in externals/install/eigenpy"
        return 0
    fi
    warn "eigenpy is missing from ${EXTERNALS_INSTALL_DIR}/eigenpy."
    warn "This project links its Python bindings against the eigenpy built here,"
    warn "not against a system copy."
    die  "run ./install.sh without --skip-externals first"
}

# ------------------------------------------------------------------------------
#  Generic external-dependency helpers
# ------------------------------------------------------------------------------

# Emit DT_RPATH rather than DT_RUNPATH.
#
# CMake's default (--enable-new-dtags) produces DT_RUNPATH, which the dynamic
# loader consults only AFTER LD_LIBRARY_PATH, so any entry there holding a
# same-named copy (/opt/ros/*/lib, /usr/local/lib, /opt/openrobots/lib, ...)
# would win over the build we just made. DT_RPATH is searched first and pins the
# resolution to externals/. This covers whatever these packages still produce as
# shared objects — eigenpy's own Python module, pinocchio's tools — and the
# system libraries they pull in.
DTAGS_LDFLAGS="-Wl,--disable-new-dtags"

# Every dependency here is built STATIC on purpose.
#
# This project hides all of them: libdyros_robot_controller.so links them in and a
# linker version script keeps their symbols local to it (--exclude-libs does the
# same for the Python module's eigenpy). Symbols in a *shared* dependency could not
# be hidden that way, and a process that also loads another copy — ROS ships a
# pinocchio and an osqp, robotpkg a qpOASES and an eigenpy — would resolve each name
# to whichever object loaded first, silently mixing two ABIs.
#
# The unversioned SONAMEs make that worse than it sounds: libosqp.so,
# libOsqpEigen.so and libeigenpy.so carry no version at all, so an already-loaded
# copy satisfies our DT_NEEDED entry outright and no RPATH can override it. Not
# being on the DT_NEEDED list in the first place is the only real fix.

# force_static_library <name> <file> <sed-expression> <still-to-patch regex>
#
# pinocchio, coal, eigenpy and urdfdom all hardcode SHARED in add_library(), so
# -DBUILD_SHARED_LIBS=OFF does not reach them and a static build needs a one-token
# patch to their CMakeLists.
#
# Idempotent: re-running finds nothing left to replace and says so.
force_static_library() {
    local name="$1" file="${EXTERNALS_DIR}/$2" expr="$3"

    [[ -f "${file}" ]] || die "${name}: expected ${file} to exist"

    if ! grep -qE "$4" "${file}"; then
        info "${name}: already patched for a static build"
        return 0
    fi

    log "${name}: patching $2 to build STATIC"
    sed -i "${expr}" "${file}"

    grep -qE "$4" "${file}" && die "${name}: static patch did not apply to ${file}"
    return 0
}

# clone_source <name> <url> <ref>
clone_source() {
    local name="$1" url="$2" ref="$3"
    local src="${EXTERNALS_DIR}/${name}"

    if [[ ${FORCE_CLONE} -eq 1 && -d "${src}" ]]; then
        info "removing existing checkout ${src}"
        rm -rf "${src}"
    fi

    if [[ -d "${src}/.git" ]]; then
        info "reusing existing checkout at externals/${name}"
        if [[ -n "${ref}" ]]; then
            git -C "${src}" fetch --tags --depth 1 origin "${ref}" 2>/dev/null || git -C "${src}" fetch --tags origin
            git -C "${src}" checkout --force "${ref}"
            git -C "${src}" submodule update --init --recursive
        fi
        return 0
    fi

    if [[ -z "${ref}" ]]; then
        warn "${name}: no version pinned, cloning the default branch HEAD"
        git clone --depth 1 --recurse-submodules --shallow-submodules "${url}" "${src}"
        return 0
    fi

    log "cloning ${name} @ ${ref}"

    # A full commit sha cannot be given to `clone --branch`, but GitHub does
    # serve it to a shallow `fetch`, which is far cheaper than a full clone.
    if [[ "${ref}" =~ ^[0-9a-f]{40}$ ]]; then
        git init -q "${src}"
        git -C "${src}" remote add origin "${url}"
        if git -C "${src}" fetch --depth 1 origin "${ref}" 2>/dev/null; then
            git -C "${src}" checkout --force FETCH_HEAD
            git -C "${src}" submodule update --init --recursive --depth 1
            return 0
        fi
        info "shallow fetch of '${ref}' refused by the server"
        rm -rf "${src}"
    fi

    if ! git clone --depth 1 --branch "${ref}" --recurse-submodules --shallow-submodules \
                   "${url}" "${src}" 2>/dev/null; then
        info "shallow clone of '${ref}' failed, falling back to a full clone"
        rm -rf "${src}"
        git clone "${url}" "${src}"
        git -C "${src}" checkout --force "${ref}"
        git -C "${src}" submodule update --init --recursive
    fi
}

# build_and_install <name> [extra cmake args...]
build_and_install() {
    local name="$1"; shift
    local src="${EXTERNALS_DIR}/${name}"
    local build="${src}/build"
    local prefix="${EXTERNALS_INSTALL_DIR}/${name}"

    log "configuring ${name}"
    mkdir -p "${build}"
    cmake -S "${src}" -B "${build}" \
        --no-warn-unused-cli \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
        -DCMAKE_INSTALL_PREFIX="${prefix}" \
        -DCMAKE_PREFIX_PATH="$(external_prefix_list ';')" \
        -DCMAKE_INSTALL_RPATH="$(external_rpath_list ';')" \
        -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
        -DCMAKE_SHARED_LINKER_FLAGS="${DTAGS_LDFLAGS}" \
        -DCMAKE_MODULE_LINKER_FLAGS="${DTAGS_LDFLAGS}" \
        -DCMAKE_EXE_LINKER_FLAGS="${DTAGS_LDFLAGS}" \
        -DBUILD_TESTING=OFF \
        "$@"

    log "building ${name} (-j${JOBS})"
    cmake --build "${build}" --parallel "${JOBS}"

    log "installing ${name} -> externals/install/${name}"
    cmake --install "${build}"
}

# drop_stale_shared <name> <glob> [<glob>...]
#
# `cmake --install` only ever adds files. Re-running this script over a tree that
# an earlier version of it built — back when these packages were shared — would
# leave the old .so sitting next to the new .a, and both CMake's find_library and
# the linker prefer the .so. Remove them so the static build is all there is to
# find, and so a stale libosqp.so cannot end up as a DT_NEEDED entry again.
drop_stale_shared() {
    local name="$1"; shift
    local libdir="${EXTERNALS_INSTALL_DIR}/${name}/lib" glob f

    for glob in "$@"; do
        for f in "${libdir}/"${glob}; do
            [[ -e "${f}" || -L "${f}" ]] || continue
            info "${name}: removing stale shared library $(basename "${f}")"
            rm -f "${f}"
        done
    done
}

# Prefixes of every external package that is already installed, joined by $1.
external_prefix_list() {
    local sep="${1:-;}" out="" pkg
    for pkg in "${EXTERNAL_PACKAGES[@]}"; do
        if [[ -d "${EXTERNALS_INSTALL_DIR}/${pkg}" ]]; then
            out+="${EXTERNALS_INSTALL_DIR}/${pkg}${sep}"
        fi
    done
    printf '%s' "${out%"${sep}"}"
}

external_rpath_list() {
    local sep="${1:-;}" out="" pkg
    for pkg in "${EXTERNAL_PACKAGES[@]}"; do
        if [[ -d "${EXTERNALS_INSTALL_DIR}/${pkg}/lib" ]]; then
            out+="${EXTERNALS_INSTALL_DIR}/${pkg}/lib${sep}"
        fi
    done
    printf '%s' "${out%"${sep}"}"
}

# ------------------------------------------------------------------------------
#  Per-dependency recipes
# ------------------------------------------------------------------------------

install_osqp() {
    step "osqp ${OSQP_VERSION:-<HEAD>}"
    clone_source osqp "${OSQP_REPO}" "${OSQP_VERSION}"
    # The option names differ between the 0.6.x and 1.x lines; passing both is
    # harmless thanks to --no-warn-unused-cli. Static only: osqp-eigen then picks
    # osqp::osqpstatic on its own (see its cmake/OsqpEigenDependencies.cmake).
    build_and_install osqp \
        -DBUILD_SHARED_LIBS=OFF \
        -DOSQP_BUILD_SHARED_LIB=OFF \
        -DOSQP_BUILD_STATIC_LIB=ON \
        -DOSQP_BUILD_DEMO_EXE=OFF \
        -DOSQP_BUILD_UNITTESTS=OFF \
        -DUNITTESTS=OFF
    drop_stale_shared osqp 'libosqp.so*'
}

install_osqp_eigen() {
    step "osqp-eigen ${OSQP_EIGEN_VERSION:-<HEAD>}"
    clone_source osqp-eigen "${OSQP_EIGEN_REPO}" "${OSQP_EIGEN_VERSION}"
    build_and_install osqp-eigen \
        -DBUILD_SHARED_LIBS=OFF \
        -DOSQPEIGEN_BUILD_TESTING=OFF
    drop_stale_shared osqp-eigen 'libOsqpEigen.so*'
}

install_qpoases() {
    step "qpOASES ${QPOASES_VERSION:-<HEAD>}"
    clone_source qpoases "${QPOASES_REPO}" "${QPOASES_VERSION}"
    # BUILD_SHARED_LIBS already defaults to OFF upstream; set it anyway so a
    # value cached in an existing build tree cannot carry over.
    build_and_install qpoases \
        -DBUILD_SHARED_LIBS=OFF \
        -DQPOASES_BUILD_EXAMPLES=OFF

    # Some qpOASES revisions ship an incomplete install() rule; make sure the
    # headers and the library really landed in the prefix.
    local src="${EXTERNALS_DIR}/qpoases"
    local prefix="${EXTERNALS_INSTALL_DIR}/qpoases"
    if [[ ! -f "${prefix}/include/qpOASES.hpp" ]]; then
        warn "qpOASES did not install its headers; copying them manually"
        mkdir -p "${prefix}/include"
        cp -a "${src}/include/qpOASES.hpp" "${src}/include/qpOASES" "${prefix}/include/"
    fi
    if [[ ! -f "${prefix}/lib/libqpOASES.a" ]]; then
        warn "qpOASES did not install its library; copying it manually"
        mkdir -p "${prefix}/lib"
        local found
        found="$(find "${src}/build" -maxdepth 3 -name 'libqpOASES.a' -print -quit)"
        [[ -n "${found}" ]] || die "no libqpOASES.a produced by the qpOASES build"
        cp -a "${found}" "${prefix}/lib/"
    fi
    drop_stale_shared qpoases 'libqpOASES.so*'
}

install_daqp() {
    step "DAQP ${DAQP_VERSION:-<HEAD>}"
    clone_source daqp "${DAQP_REPO}" "${DAQP_VERSION}"
    # Upstream builds its static (daqpstat) and its shared (daqp) library
    # unconditionally; this project links the static one only.
    build_and_install daqp
    drop_stale_shared daqp 'libdaqp.so*'
}

install_eigenpy() {
    step "eigenpy ${EIGENPY_VERSION:-<HEAD>}"
    clone_source eigenpy "${EIGENPY_REPO}" "${EIGENPY_VERSION}"
    force_static_library eigenpy "eigenpy/CMakeLists.txt" \
        's/^add_library(\${PROJECT_NAME} SHARED /add_library(${PROJECT_NAME} STATIC /' \
        '^add_library\(\$\{PROJECT_NAME\} SHARED '
    build_and_install eigenpy \
        -DBUILD_SHARED_LIBS=OFF \
        -DPYTHON_EXECUTABLE="$(command -v "${PYTHON_BIN}")" \
        -DBUILD_TESTING_SCIPY=OFF \
        -DBUILD_WITH_CHOLMOD_SUPPORT=OFF \
        -DINSTALL_DOCUMENTATION=OFF \
        -DGENERATE_PYTHON_STUBS=OFF
    drop_stale_shared eigenpy 'libeigenpy.so*'
}

install_coal() {
    step "coal ${COAL_VERSION:-<HEAD>}"
    clone_source coal "${COAL_REPO}" "${COAL_VERSION}"
    force_static_library coal "coal/src/CMakeLists.txt" \
        '/^add_library($/,/^)$/ s/^  SHARED$/  STATIC/' \
        '^  SHARED$'
    # Python bindings are off on purpose: the Python-side collision API is not
    # used here, and a second 'coal' module on PYTHONPATH would only compete
    # with whatever the machine already provides.
    build_and_install coal \
        -DBUILD_SHARED_LIBS=OFF \
        -DBUILD_PYTHON_INTERFACE=OFF \
        -DINSTALL_DOCUMENTATION=OFF \
        -DGENERATE_PYTHON_STUBS=OFF

    # Repair the installed config: built static, coal exports
    # "$<LINK_ONLY:assimp::assimp>" in its link interface but never calls
    # find_dependency(assimp), so *anything* that finds coal — directly, or
    # through pinocchio's config — dies at configure time with
    #
    #     The link interface of target "coal::coal" contains: assimp::assimp
    #     but the target was not found.
    #
    # Patching the installed file rather than only injecting the lookup into our
    # own builds keeps this tree self-contained, so the failure cannot reach
    # anyone who finds coal by another route.
    local coal_config="${EXTERNALS_INSTALL_DIR}/coal/lib/cmake/coal/coalConfig.cmake"
    if [[ -f "${coal_config}" ]] && ! grep -q "find_dependency(assimp" "${coal_config}"; then
        log "coal: adding the missing find_dependency(assimp) to its installed config"
        sed -i 's|^include("${CMAKE_CURRENT_LIST_DIR}/coalTargets.cmake")|# added by dyros_robot_controller/install.sh — upstream omits it (static build)\nfind_dependency(assimp)\n\n&|' \
            "${coal_config}"
        grep -q "find_dependency(assimp" "${coal_config}" \
            || die "coal: failed to patch ${coal_config}"
    fi
}

install_urdfdom_headers() {
    step "urdfdom_headers ${URDFDOM_HEADERS_VERSION:-<HEAD>}"
    clone_source urdfdom_headers "${URDFDOM_HEADERS_REPO}" "${URDFDOM_HEADERS_VERSION}"
    # Header-only (INTERFACE library): nothing to patch for a static build.
    build_and_install urdfdom_headers
}

install_urdfdom() {
    step "urdfdom ${URDFDOM_VERSION:-<HEAD>}"
    clone_source urdfdom "${URDFDOM_REPO}" "${URDFDOM_VERSION}"
    force_static_library urdfdom "urdfdom/urdf_parser/CMakeLists.txt" \
        's/^  add_library(\${add_urdfdom_library_LIBNAME} SHARED$/  add_library(${add_urdfdom_library_LIBNAME} STATIC/' \
        '^  add_library\(\$\{add_urdfdom_library_LIBNAME\} SHARED$'
    build_and_install urdfdom \
        -DBUILD_SHARED_LIBS=OFF
    drop_stale_shared urdfdom 'liburdfdom_model.so*' 'liburdfdom_world.so*' 'liburdfdom_sensor.so*'

    # Repair the installed config, same category of problem as coal+assimp
    # above: urdfdom_model/urdfdom_world link console_bridge and TinyXML2
    # PRIVATEly, which is invisible while urdfdom is shared but, built
    # static, resurfaces as a $<LINK_ONLY:...> in the exported targets'
    # link interface. Anything that then finds urdfdom -- Pinocchio, in
    # particular -- fails at configure time with
    #
    #     Target "..." links to target "console_bridge::console_bridge" /
    #     "tinyxml2::tinyxml2" but the target was not found.
    #
    # console_bridge has a normal Config-mode apt package, so a plain
    # find_package() call fixes that half. TinyXML2 does not: Ubuntu's
    # libtinyxml2-dev ships no CMake package at all, and urdfdom only
    # locates it via its own cmake/FindTinyXML2.cmake find-module, which
    # upstream never installs. Ship that module alongside the patched
    # config so a consumer's find_package(urdfdom) can fall back to it.
    local urdfdom_cmake_dir="${EXTERNALS_INSTALL_DIR}/urdfdom/lib/urdfdom/cmake"
    local urdfdom_config="${urdfdom_cmake_dir}/urdfdom-config.cmake"
    if [[ -f "${urdfdom_config}" ]]; then
        cp "${EXTERNALS_DIR}/urdfdom/cmake/FindTinyXML2.cmake" "${urdfdom_cmake_dir}/FindTinyXML2.cmake"
        if ! grep -q "find_package(console_bridge" "${urdfdom_config}"; then
            log "urdfdom: adding the missing console_bridge / TinyXML2 lookups to its installed config"
            # Inserted right after urdfdom-config.cmake's own
            # CMAKE_MODULE_PATH addition so find_package(TinyXML2) can see
            # the FindTinyXML2.cmake module just copied next to it.
            sed -i 's|^list(APPEND CMAKE_MODULE_PATH "\${urdfdom_DIR}")|&\n\n# added by dyros_robot_controller/install.sh — upstream omits these (static build)\nfind_package(console_bridge REQUIRED)\nfind_package(TinyXML2 REQUIRED)|' \
                "${urdfdom_config}"
            grep -q "find_package(console_bridge" "${urdfdom_config}" \
                || die "urdfdom: failed to patch ${urdfdom_config}"
        fi
    fi
}

install_pinocchio() {
    step "pinocchio ${PINOCCHIO_VERSION:-<HEAD>}"
    clone_source pinocchio "${PINOCCHIO_REPO}" "${PINOCCHIO_VERSION}"
    force_static_library pinocchio "pinocchio/src/CMakeLists.txt" \
        's/^    set(LIBRARY_TYPE SHARED)$/    set(LIBRARY_TYPE STATIC)/' \
        '^    set\(LIBRARY_TYPE SHARED\)$'
    # Collision support is mandatory: RobotData::computeMinDistance() uses
    # pinocchio::buildGeom(..., pinocchio::COLLISION, ...) and
    # pinocchio::computeDistance(), both of which need coal.
    # URDF support is mandatory as well (pinocchio::urdf::buildModel), and is
    # why urdfdom / urdfdom_headers are vendored above instead of left to
    # apt -- see the NOTE on them next to the version pins.
    # The Python interface stays off: this project binds pinocchio through its
    # own wrapper, and installing a second 'pinocchio' module would collide with
    # the one already on the machine.
    build_and_install pinocchio \
        -DCMAKE_PROJECT_INCLUDE="${REPO_DIR}/cmake/externals-fixups.cmake" \
        -DBUILD_SHARED_LIBS=OFF \
        -DBUILD_WITH_COLLISION_SUPPORT=ON \
        -DBUILD_WITH_URDF_SUPPORT=ON \
        -DBUILD_PYTHON_INTERFACE=OFF \
        -DBUILD_WITH_AUTODIFF_SUPPORT=OFF \
        -DBUILD_WITH_CASADI_SUPPORT=OFF \
        -DBUILD_WITH_CODEGEN_SUPPORT=OFF \
        -DBUILD_WITH_OPENMP_SUPPORT=OFF \
        -DBUILD_WITH_SDF_SUPPORT=OFF \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_UTILS=OFF \
        -DBUILD_BENCHMARK=OFF \
        -DINSTALL_DOCUMENTATION=OFF \
        -DGENERATE_PYTHON_STUBS=OFF
}

# ------------------------------------------------------------------------------
#  This project
# ------------------------------------------------------------------------------
build_project() {
    step "dyros_robot_controller"

    # `cmake --install` never removes anything, so a header that has since become
    # private stays in the prefix forever — qp/osqp.h and qp/qpoases.h moved to
    # src/ for exactly that reason and would otherwise keep offering consumers an
    # #include of <OsqpEigen/OsqpEigen.h>. The whole directory belongs to this
    # project, so clearing it is safe and keeps it equal to the source tree.
    if [[ -d "${INSTALL_DIR}/include/dyros_robot_controller" ]]; then
        info "clearing previously installed headers"
        rm -rf "${INSTALL_DIR}/include/dyros_robot_controller"
    fi

    log "configuring"
    mkdir -p "${BUILD_DIR}"
    cmake -S "${REPO_DIR}" -B "${BUILD_DIR}" \
        --no-warn-unused-cli \
        -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
        -DCMAKE_INSTALL_PREFIX="${INSTALL_DIR}" \
        -DDRC_EXTERNALS_DIR="${EXTERNALS_INSTALL_DIR}"

    log "building (-j${JOBS})"
    cmake --build "${BUILD_DIR}" --parallel "${JOBS}"

    log "installing -> install/"
    cmake --install "${BUILD_DIR}"
}

# ------------------------------------------------------------------------------
#  ~/.bashrc
# ------------------------------------------------------------------------------
BASHRC_BEGIN="# >>> dyros_robot_controller >>>"
BASHRC_END="# <<< dyros_robot_controller <<<"

update_bashrc() {
    step "Environment (~/.bashrc)"

    [[ -f "${BASHRC}" ]] || touch "${BASHRC}"

    local py_ver
    py_ver="$("${PYTHON_BIN}" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
    local site_packages="\${dyros_robot_controller_DIR}/lib/python${py_ver}/site-packages"

    # Warn if a previous installation points somewhere else.
    local existing
    existing="$(grep -oP '^\s*export\s+dyros_robot_controller_DIR=\K.*' "${BASHRC}" | tail -n1 || true)"
    existing="${existing%\"}"; existing="${existing#\"}"
    if [[ -n "${existing}" && "${existing}" != "${INSTALL_DIR}" ]]; then
        warn "~/.bashrc already exports dyros_robot_controller_DIR=${existing}"
        warn "but this run installed into ${INSTALL_DIR}."
        warn "Leaving ~/.bashrc untouched for that variable — fix it by hand if needed."
    fi

    local -a pending=()

    add_line() {  # add_line <grep-regex> <line>
        local pattern="$1" line="$2" found
        if found="$(grep -m1 -E "${pattern}" "${BASHRC}")"; then
            info "already in ~/.bashrc: ${found}"
        else
            pending+=("${line}")
        fi
    }

    add_line '^[[:space:]]*export[[:space:]]+dyros_robot_controller_DIR=' \
             "export dyros_robot_controller_DIR=\"${INSTALL_DIR}\""
    add_line '^[[:space:]]*export[[:space:]]+LD_LIBRARY_PATH=.*dyros_robot_controller' \
             'export LD_LIBRARY_PATH="$dyros_robot_controller_DIR/lib:$LD_LIBRARY_PATH"'
    add_line '^[[:space:]]*export[[:space:]]+PYTHONPATH=.*dyros_robot_controller_DIR' \
             "export PYTHONPATH=\"${site_packages}:\$PYTHONPATH\""
    add_line '^[[:space:]]*export[[:space:]]+CMAKE_PREFIX_PATH=.*dyros_robot_controller_DIR' \
             'export CMAKE_PREFIX_PATH="$dyros_robot_controller_DIR:$CMAKE_PREFIX_PATH"'

    # No PYTHONPATH entry for externals/install/eigenpy, deliberately.
    #
    # The wrapper carries its own eigenpy, linked in statically and hidden by
    # --exclude-libs, so it no longer matters which eigenpy 'import eigenpy'
    # resolves to — and putting this one first would push a private build ahead
    # of whatever the user's own code expects. Earlier versions of this script
    # added the entry; remove it by hand from ~/.bashrc if it is still there.

    if [[ ${EXPORT_EXTERNALS_CMAKE_PATH} -eq 1 ]]; then
        add_line '^[[:space:]]*export[[:space:]]+CMAKE_PREFIX_PATH=.*externals/install' \
                 "export CMAKE_PREFIX_PATH=\"$(external_prefix_list ':'):\$CMAKE_PREFIX_PATH\""
    fi

    if [[ ${#pending[@]} -eq 0 ]]; then
        info "nothing to add, ~/.bashrc is already up to date"
        return 0
    fi

    log "appending ${#pending[@]} line(s) to ~/.bashrc"
    {
        printf '\n%s\n' "${BASHRC_BEGIN}"
        printf '%s\n' "${pending[@]}"
        printf '%s\n' "${BASHRC_END}"
    } >> "${BASHRC}"
    printf '%s\n' "${pending[@]}" | sed 's/^/    /'
}

# ------------------------------------------------------------------------------
#  Main
# ------------------------------------------------------------------------------
main() {
    step "dyros_robot_controller installer"
    info "repository        : ${REPO_DIR}"
    info "build type        : ${BUILD_TYPE}"
    info "parallel jobs     : ${JOBS}"
    info "externals prefix  : ${EXTERNALS_INSTALL_DIR}"
    info "install prefix    : ${INSTALL_DIR}"

    if [[ ${DO_CLEAN} -eq 1 ]]; then
        step "Cleaning"
        local pkg
        for pkg in "${EXTERNAL_PACKAGES[@]}"; do
            rm -rf "${EXTERNALS_DIR}/${pkg}/build"
        done
        rm -rf "${EXTERNALS_INSTALL_DIR}" "${BUILD_DIR}" "${INSTALL_DIR}"
        info "removed build trees and install prefixes"
    fi

    if [[ ${DO_EXTERNALS} -eq 1 ]]; then
        check_system_deps
        mkdir -p "${EXTERNALS_DIR}" "${EXTERNALS_INSTALL_DIR}"
        install_osqp
        install_osqp_eigen
        install_qpoases
        install_daqp
        install_eigenpy
        install_coal
        install_urdfdom_headers
        install_urdfdom
        install_pinocchio
    else
        info "skipping externals (--skip-externals)"
    fi

    if [[ ${DO_PROJECT} -eq 1 ]]; then
        check_eigenpy
        build_project
    fi

    if [[ ${DO_BASHRC} -eq 1 ]]; then
        update_bashrc
    fi

    step "Done"
    if [[ ${DO_PROJECT} -eq 1 ]]; then
        info "library : ${INSTALL_DIR}/lib/libdyros_robot_controller.so"
        info "python  : ${INSTALL_DIR}/lib/python*/site-packages/drc"
    fi
    printf '\nOpen a new shell or run:  %ssource ~/.bashrc%s\n\n' "${C_GREEN}" "${C_RESET}"
}

main "$@"
