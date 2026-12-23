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

// The boundary between QPBase and the QP solver libraries.
//
// Everything that includes an OsqpEigen or qpOASES header is reached from here
// and from nowhere else, so DRC_USE_OSQP / DRC_USE_QPOASES stay private to this
// build and the solver libraries stay invisible to consumers.

#include "dyros_robot_controller/qp/backend.h"

#include "qp/osqp_backend.h"
#include "qp/qpoases_backend.h"
#include "qp/daqp_backend.h"

#if !defined(DRC_USE_OSQP) && !defined(DRC_USE_QPOASES)
#error "QPBase requires at least one QP backend; CMake enables whichever of osqp-eigen / qpOASES it finds and fails the configure step when neither is present"
#endif

namespace drc
{
    namespace QP
    {
        bool isSolverAvailable(SolverType type)
        {
#ifdef DRC_USE_OSQP
            if (type == SolverType::OSQP) return true;
#endif
#ifdef DRC_USE_QPOASES
            if (type == SolverType::QPOASES) return true;
#endif
#ifdef DRC_USE_DAQP
            if (type == SolverType::DAQP) return true;
#endif
            (void)type;
            return false;
        }

        std::unique_ptr<QPSolverBackend> makeSolverBackend(SolverType type)
        {
#ifdef DRC_USE_OSQP
            if (type == SolverType::OSQP)
                return std::unique_ptr<QPSolverBackend>(new OsqpBackend());
#endif
#ifdef DRC_USE_QPOASES
            if (type == SolverType::QPOASES)
                return std::unique_ptr<QPSolverBackend>(new QpoasesBackend());
#endif
#ifdef DRC_USE_DAQP
            if (type == SolverType::DAQP)
                return std::unique_ptr<QPSolverBackend>(new DaqpBackend());
#endif
            (void)type;
            return nullptr;
        }
    } // namespace QP
} // namespace drc
