// Copyright 2026 Electronics and Telecommunications Research Institute (ETRI)
//
// Developed by Yoon Junheon at the Dynamic Robotic Systems Laboratory (DYROS),
// Seoul National University, under a research agreement with ETRI.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// ============================================================================
//  INTERNAL HEADER — deliberately not installed.
//
//  This is the only place where pinocchio's types are visible. Everything
//  pinocchio-shaped lives behind Manipulator::PinocchioData, which the public
//  headers know only as an incomplete type, so a consumer of this library never
//  needs — and never sees — a pinocchio header.
//
//  That matters because pinocchio is normally impossible to isolate: its types
//  appear in class layouts, so a consumer compiling against a *different*
//  pinocchio than the one this library calls gets no diagnostic at all, just
//  disagreeing layouts for Model/Data/GeometryData, garbage nq/nv, and a
//  std::bad_alloc or a corrupted heap on the first pinocchio::Data(model).
//  Platforms that ship their own pinocchio (ROS does) make that easy to hit.
//
//  Together with the static link and the linker version script in
//  CMakeLists.txt — which keep every pinocchio symbol local to
//  libdyros_robot_controller.so — this lets a process load another pinocchio
//  for its own use without either copy disturbing the other.
// ============================================================================

#pragma once

#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/collision/coal-pinocchio-conversions.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/parsers/srdf.hpp>

namespace drc
{
    namespace Manipulator
    {
        /**
         * @brief The pinocchio state of a RobotData, hidden from the public headers.
         *
         * Held by RobotData as a std::unique_ptr<PinocchioData>. Derived classes in
         * other translation units reach it through RobotData::pin().
         */
        struct PinocchioData
        {
            pinocchio::Model        model;       // Robot's structure containing joints, frames, inertias etc.
            pinocchio::Data         data;        // Storage for computation results.
            pinocchio::GeometryModel geom_model; // Geometry objects aligned with each link's frames. (static)
            pinocchio::GeometryData  geom_data;  // Poses of all geometry objects at the current configuration.
        };
    } // namespace Manipulator
} // namespace drc
