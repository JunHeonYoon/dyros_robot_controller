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
//  This is the only place where osqp-eigen's (and, through it, osqp's) types
//  are visible. The public headers know the backend only as the abstract
//  QP::QPSolverBackend interface, which is spelled in Eigen types alone, so a
//  consumer of this library never compiles an OsqpEigen header.
//
//  That matters because both libraries carry an unversioned SONAME
//  (libosqp.so, libOsqpEigen.so) and ROS ships an osqp of its own. A consumer
//  that compiled against a different osqp than the one this library calls gets
//  no diagnostic — just a differently sized OSQPSettings/OSQPSolver and
//  undefined behaviour on the first solve. Together with the static link and
//  the linker version script in CMakeLists.txt, keeping this header private
//  lets a process hold another osqp without either copy disturbing the other.
// ============================================================================

#pragma once

#ifdef DRC_USE_OSQP

#include <iostream>

#include "OsqpEigen/OsqpEigen.h"
#include "dyros_robot_controller/qp/backend.h"

namespace drc
{
    namespace QP
    {
        /**
         * @brief OSQP (via osqp-eigen) solver backend.
         *
         * Keeps a persistent solver instance and warm-starts each solve from the
         * previous primal/dual solution to minimize per-cycle setup cost.
         */
        class OsqpBackend : public QPSolverBackend
        {
            public:
                OsqpBackend() : init_nx_(0), init_nc_(0), warm_start_ready_(false) {}

                const char* name() const override { return "osqp"; }

                void reset() override
                {
                    if (solver_.isInitialized())
                    {
                        solver_.clearSolverVariables();
                        solver_.clearSolver();
                    }
                    // clearSolver() leaves OsqpEigen::Data's "already set" flags standing, so
                    // without this the next cold start fails on setHessianMatrix().
                    solver_.data()->clearHessianMatrix();
                    solver_.data()->clearLinearConstraintsMatrix();
                    warm_start_ready_ = false;
                    init_nx_ = 0;
                    init_nc_ = 0;
                }

                bool solve(const QPData &d, MatrixXd &sol,
                           TimeDuration &ts, SuhanBenchmark &timer) override
                {
                    // Re-assigning q_/l_/u_ at a new size moves their buffers, which the
                    // solver still points into, so a dimension change must cold-start.
                    if (d.nx != init_nx_ || d.nc != init_nc_) reset();

                    SparseMatrix<double> P = d.P->sparseView();
                    SparseMatrix<double> A = d.A->sparseView();
                    // Members, not locals: osqp-eigen stores raw pointers to the gradient and
                    // the bounds rather than copying them, and re-reads them whenever it
                    // re-runs osqp_setup internally (updateHessianMatrix() does that when the
                    // sparsity pattern changes). They have to stay alive for as long as the
                    // solver does. Non-const because osqp-eigen takes a mutable Eigen::Ref.
                    q_ = *d.q; l_ = *d.l; u_ = *d.u;

                    // The solver's own flag, not a local copy of it: osqp-eigen tears the
                    // solver down on its internal re-init path, and a stale local would
                    // wedge every later cycle in the update branch below.
                    if (!solver_.isInitialized())
                    {
                        // settings
                        solver_.settings()->setWarmStart(true);
                        // solver_.settings()->getSettings()->eps_abs = 1e-4;
                        // solver_.settings()->getSettings()->eps_rel = 1e-5;
                        solver_.settings()->getSettings()->verbose = false;
                        solver_.settings()->getSettings()->time_limit = d.time_limit;

                        // set the initial data of the QP solver
                        solver_.data()->setNumberOfVariables(d.nx);
                        solver_.data()->setNumberOfConstraints(d.nc);
                        if (!solver_.data()->setHessianMatrix(P))           return fail("setHessianMatrix");
                        if (!solver_.data()->setGradient(q_))               return fail("setGradient");
                        if (!solver_.data()->setLinearConstraintsMatrix(A)) return fail("setLinearConstraintsMatrix");
                        if (!solver_.data()->setLowerBound(l_))             return fail("setLowerBound");
                        if (!solver_.data()->setUpperBound(u_))             return fail("setUpperBound");

                        // instantiate the solver
                        if (!solver_.initSolver()) return fail("initSolver");
                        init_nx_ = d.nx;
                        init_nc_ = d.nc;
                    }
                    else
                    {
                        if (!solver_.updateHessianMatrix(P))           return fail("updateHessianMatrix");
                        if (!solver_.updateGradient(q_))               return fail("updateGradient");
                        if (!solver_.updateLinearConstraintsMatrix(A)) return fail("updateLinearConstraintsMatrix");
                        if (!solver_.updateBounds(l_, u_))             return fail("updateBounds");
                    }

                    if (warm_start_ready_ &&
                        last_primal_.size() == d.nx &&
                        last_dual_.size()   == d.nc &&
                        last_primal_.allFinite() &&
                        last_dual_.allFinite())
                    {
                        solver_.setWarmStart(last_primal_, last_dual_);
                    }
                    else
                    {
                        warm_start_ready_ = false;
                    }

                    ts.set_solver = timer.elapsedAndReset();

                    // solve the QP problem
                    if (solver_.solveProblem() != OsqpEigen::ErrorExitFlag::NoError)
                    {
                        clearWarmStart(d);
                        return fail("solveProblem returned error");
                    }
                    qp_status_ = solver_.getStatus();
                    if (qp_status_ != OsqpEigen::Status::Solved &&
                        qp_status_ != OsqpEigen::Status::SolvedInaccurate &&
                        qp_status_ != OsqpEigen::Status::TimeLimitReached)
                    {
                        std::cerr << "[QP] FAILED: status=" << statusToString(qp_status_) << std::endl;
                        clearWarmStart(d);
                        warm_start_ready_ = false;
                        return false;
                    }
                    if (qp_status_ == OsqpEigen::Status::TimeLimitReached)
                        std::cerr << "[QP] WARNING: TimeLimitReached, using best-effort solution" << std::endl;

                    ts.solve_qp = timer.elapsedAndReset();

                    sol = solver_.getSolution();
                    const VectorXd dual_sol = solver_.getDualSolution();

                    if (sol.rows() != d.nx || sol.cols() != 1 || !sol.allFinite() ||
                        dual_sol.size() != d.nc || !dual_sol.allFinite())
                    {
                        std::cerr << "[QP] FAILED: solution is non-finite or wrong size"
                                  << " sol_finite=" << sol.allFinite()
                                  << " dual_finite=" << dual_sol.allFinite() << std::endl;
                        clearWarmStart(d);
                        warm_start_ready_ = false;
                        return false;
                    }

                    last_primal_ = sol;
                    last_dual_   = dual_sol;
                    warm_start_ready_ = true;

                    return true;
                }

            private:
                /**
                 * @brief Report a solver-state failure and drop the solver so the next
                 *        solve() cold-starts. Without the reset a single failure inside
                 *        osqp-eigen's internal re-init leaves the solver deallocated and
                 *        every later cycle fails with "solver has not been initialized".
                 */
                bool fail(const char* what)
                {
                    std::cerr << "[QP] FAILED: " << what << std::endl;
                    reset();
                    return false;
                }

                void clearWarmStart(const QPData &d)
                {
                    last_primal_.setZero(d.nx);
                    last_dual_.setZero(d.nc);
                }

                static const char* statusToString(OsqpEigen::Status s)
                {
                    switch(s)
                    {
                        case OsqpEigen::Status::Solved:                      return "Solved";
                        case OsqpEigen::Status::SolvedInaccurate:            return "SolvedInaccurate";
                        case OsqpEigen::Status::PrimalInfeasible:            return "PrimalInfeasible";
                        case OsqpEigen::Status::PrimalInfeasibleInaccurate:  return "PrimalInfeasibleInaccurate";
                        case OsqpEigen::Status::DualInfeasible:              return "DualInfeasible";
                        case OsqpEigen::Status::DualInfeasibleInaccurate:    return "DualInfeasibleInaccurate";
                        case OsqpEigen::Status::MaxIterReached:              return "MaxIterReached";
                        case OsqpEigen::Status::TimeLimitReached:            return "TimeLimitReached";
                        case OsqpEigen::Status::NonCvx:                      return "NonCvx";
                        default:                                              return "Unknown";
                    }
                }

                OsqpEigen::Solver solver_;      // Persistent solver instance to avoid re-init
                OsqpEigen::Status qp_status_;   // Status of the most recent solve

                // Gradient and bounds handed to the solver. osqp-eigen keeps raw pointers to
                // them instead of copying, so they must outlive each solve() call.
                VectorXd q_;                    // Gradient
                VectorXd l_;                    // Lower bounds
                VectorXd u_;                    // Upper bounds

                int init_nx_;                   // nx the solver was initialized with (0 if not)
                int init_nc_;                   // nc the solver was initialized with (0 if not)

                VectorXd last_primal_;          // Primal solution from previous solve (warm start)
                VectorXd last_dual_;            // Dual solution from previous solve (warm start)
                bool warm_start_ready_;         // True if warm start data is available
        };
    } // namespace QP
} // namespace drc

#endif // DRC_USE_OSQP
