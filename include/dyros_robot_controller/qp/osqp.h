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
                OsqpBackend() : solver_initialized_(false), warm_start_ready_(false) {}

                const char* name() const override { return "osqp"; }

                void reset() override
                {
                    if (solver_initialized_)
                    {
                        solver_.clearSolverVariables();
                        solver_.clearSolver();
                    }
                    solver_initialized_ = false;
                    warm_start_ready_   = false;
                }

                bool solve(const QPData &d, MatrixXd &sol,
                           TimeDuration &ts, SuhanBenchmark &timer) override
                {
                    SparseMatrix<double> P = d.P->sparseView();
                    SparseMatrix<double> A = d.A->sparseView();
                    // Local mutable copies: osqp-eigen takes non-const Eigen::Ref for these.
                    VectorXd q = *d.q, l = *d.l, u = *d.u;

                    if (!solver_initialized_)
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
                        if (!solver_.data()->setHessianMatrix(P))           { std::cerr << "[QP] FAILED: setHessianMatrix" << std::endl; return false; }
                        if (!solver_.data()->setGradient(q))               { std::cerr << "[QP] FAILED: setGradient" << std::endl; return false; }
                        if (!solver_.data()->setLinearConstraintsMatrix(A)) { std::cerr << "[QP] FAILED: setLinearConstraintsMatrix" << std::endl; return false; }
                        if (!solver_.data()->setLowerBound(l))             { std::cerr << "[QP] FAILED: setLowerBound" << std::endl; return false; }
                        if (!solver_.data()->setUpperBound(u))             { std::cerr << "[QP] FAILED: setUpperBound" << std::endl; return false; }

                        // instantiate the solver
                        if (!solver_.initSolver()) { std::cerr << "[QP] FAILED: initSolver" << std::endl; return false; }
                        solver_initialized_ = true;
                    }
                    else
                    {
                        if (!solver_.updateHessianMatrix(P))           { std::cerr << "[QP] FAILED: updateHessianMatrix" << std::endl; return false; }
                        if (!solver_.updateGradient(q))                { std::cerr << "[QP] FAILED: updateGradient" << std::endl; return false; }
                        if (!solver_.updateLinearConstraintsMatrix(A)) { std::cerr << "[QP] FAILED: updateLinearConstraintsMatrix" << std::endl; return false; }
                        if (!solver_.updateBounds(l, u))               { std::cerr << "[QP] FAILED: updateBounds" << std::endl; return false; }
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
                        std::cerr << "[QP] FAILED: solveProblem returned error" << std::endl;
                        clearWarmStart(d);
                        return false;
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
                bool solver_initialized_;       // True if solver has been initialized at least once

                VectorXd last_primal_;          // Primal solution from previous solve (warm start)
                VectorXd last_dual_;            // Dual solution from previous solve (warm start)
                bool warm_start_ready_;         // True if warm start data is available
        };
    } // namespace QP
} // namespace drc

#endif // DRC_USE_OSQP
