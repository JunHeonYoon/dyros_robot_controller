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
//  This is the only place where qpOASES' types are visible. The public headers
//  know the backend only as the abstract QP::QPSolverBackend interface, which
//  is spelled in Eigen types alone, so a consumer of this library never
//  compiles <qpOASES.hpp> and never needs a qpOASES on its include path.
//
//  Together with the static link and the linker version script in
//  CMakeLists.txt, that lets a process hold another qpOASES — robotpkg ships
//  one under /opt/openrobots — without either copy disturbing the other.
// ============================================================================

#pragma once

#ifdef DRC_USE_QPOASES

#include <iostream>
#include <memory>

#include <qpOASES.hpp>
#include "dyros_robot_controller/qp/backend.h"

namespace drc
{
    namespace QP
    {
        /**
         * @brief qpOASES solver backend.
         *
         * qpOASES handles simple variable bounds (lb <= x <= ub) separately from
         * general constraints (lbA <= A x <= ubA). The bound rows that QPBase stacks
         * on top of A are therefore recovered from l_bound/u_bound, while only the
         * inequality + equality rows are passed as the general-constraint block.
         * A persistent SQProblem hot-starts each solve when the dimensions are stable,
         * mirroring the warm-start behaviour of the OSQP backend.
         */
        class QpoasesBackend : public QPSolverBackend
        {
            public:
                QpoasesBackend() : solver_initialized_(false), warm_start_ready_(false) {}

                const char* name() const override { return "qpoases"; }

                void reset() override
                {
                    solver_.reset();
                    nV_ = -1;
                    nC_ = -1;
                    solver_initialized_ = false;
                    warm_start_ready_   = false;
                }

                bool solve(const QPData &d, MatrixXd &sol,
                           TimeDuration &ts, SuhanBenchmark &timer) override
                {
                    using qpOASES::real_t;
                    const double INF = qpOASES::INFTY;

                    const int nV = d.nx;
                    const int nC = d.nineqc + d.neqc;

                    // Hessian + gradient (qpOASES expects row-major dense storage).
                    Matrix<double, Dynamic, Dynamic, RowMajor> H = *d.P;
                    VectorXd g = *d.q;

                    // Variable bounds (lb <= x <= ub).
                    VectorXd lb, ub;
                    if (d.nbc == d.nx)
                    {
                        lb = *d.l_bound;
                        ub = *d.u_bound;
                    }
                    else
                    {
                        lb.setConstant(nV, -INF);
                        ub.setConstant(nV,  INF);
                    }
                    clampToInfty(lb, INF);
                    clampToInfty(ub, INF);

                    // General constraints (lbA <= A x <= ubA): inequality + equality rows
                    // sit below the bound rows in the stacked A/l/u.
                    Matrix<double, Dynamic, Dynamic, RowMajor> A;
                    VectorXd lbA, ubA;
                    if (nC > 0)
                    {
                        A   = d.A->block(d.nbc, 0, nC, d.nx);
                        lbA = d.l->segment(d.nbc, nC);
                        ubA = d.u->segment(d.nbc, nC);
                        clampToInfty(lbA, INF);
                        clampToInfty(ubA, INF);
                    }

                    real_t *Hptr   = H.data();
                    real_t *gptr   = g.data();
                    real_t *lbptr  = lb.data();
                    real_t *ubptr  = ub.data();
                    real_t *Aptr   = (nC > 0) ? A.data()   : nullptr;
                    real_t *lbAptr = (nC > 0) ? lbA.data() : nullptr;
                    real_t *ubAptr = (nC > 0) ? ubA.data() : nullptr;

                    // (Re)create + configure the solver when the problem dimensions change.
                    if (!solver_ || nV_ != nV || nC_ != nC)
                    {
                        solver_.reset(new qpOASES::SQProblem(nV, nC));
                        qpOASES::Options options;
                        options.setToMPC();                  // fast settings for real-time control
                        options.printLevel = qpOASES::PL_NONE;
                        solver_->setOptions(options);
                        nV_ = nV;
                        nC_ = nC;
                        solver_initialized_ = false;
                        warm_start_ready_   = false;
                    }

                    ts.set_solver = timer.elapsedAndReset();

                    // Solve: cold init() on the first solve for these dimensions, warm
                    // hotstart() afterwards (the analogue of OSQP's setWarmStart()).
                    int nWSR = 1000;
                    real_t cputime = d.time_limit;
                    qpOASES::returnValue ret;
                    if (!solver_initialized_ || !warm_start_ready_)
                        ret = solver_->init(Hptr, gptr, Aptr, lbptr, ubptr, lbAptr, ubAptr, nWSR, &cputime);
                    else
                        ret = solver_->hotstart(Hptr, gptr, Aptr, lbptr, ubptr, lbAptr, ubAptr, nWSR, &cputime);
                    solver_initialized_ = true;
                    qp_status_ = solver_->getStatus();

                    if (ret != qpOASES::SUCCESSFUL_RETURN && ret != qpOASES::RET_MAX_NWSR_REACHED)
                    {
                        std::cerr << "[QP] FAILED: qpOASES returnValue=" << returnValueToString(ret)
                                  << " status=" << statusToString(qp_status_) << std::endl;
                        clearWarmStart(nV, nC);
                        warm_start_ready_   = false;
                        solver_initialized_ = false;
                        return false;
                    }
                    if (ret == qpOASES::RET_MAX_NWSR_REACHED)
                        std::cerr << "[QP] WARNING: qpOASES reached iteration/time limit, using best-effort solution" << std::endl;

                    ts.solve_qp = timer.elapsedAndReset();

                    // Retrieve primal and dual solutions (qpOASES dual is sized nV + nC:
                    // multipliers for the variable bounds followed by the constraints).
                    VectorXd primal(nV);
                    VectorXd dual(nV + nC);
                    if (solver_->getPrimalSolution(primal.data()) != qpOASES::SUCCESSFUL_RETURN ||
                        solver_->getDualSolution(dual.data())     != qpOASES::SUCCESSFUL_RETURN)
                    {
                        std::cerr << "[QP] FAILED: qpOASES could not retrieve primal/dual solution" << std::endl;
                        clearWarmStart(nV, nC);
                        warm_start_ready_   = false;
                        solver_initialized_ = false;
                        return false;
                    }

                    if (primal.size() != nV || !primal.allFinite() ||
                        dual.size() != nV + nC || !dual.allFinite())
                    {
                        std::cerr << "[QP] FAILED: solution is non-finite or wrong size"
                                  << " primal_finite=" << primal.allFinite()
                                  << " dual_finite=" << dual.allFinite() << std::endl;
                        clearWarmStart(nV, nC);
                        warm_start_ready_   = false;
                        solver_initialized_ = false;
                        return false;
                    }

                    sol          = primal;
                    last_primal_ = primal;
                    last_dual_   = dual;
                    warm_start_ready_ = true;

                    return true;
                }

                /**
                 * @brief Objective value 1/2 x' P x + q' x at the latest solution.
                 *        Analogue of inspecting OSQP's solution; valid after a successful solve.
                 */
                double getObjVal() const { return solver_ ? solver_->getObjVal() : 0.0; }

            private:
                /**
                 * @brief Clamp constraint bounds into qpOASES' representable range.
                 */
                static void clampToInfty(VectorXd &v, double inf)
                {
                    for (int i = 0; i < v.size(); ++i)
                    {
                        if (v(i) >  inf) v(i) =  inf;
                        if (v(i) < -inf) v(i) = -inf;
                    }
                }

                void clearWarmStart(int nV, int nC)
                {
                    last_primal_.setZero(nV);
                    last_dual_.setZero(nV + nC);
                }

                static const char* statusToString(qpOASES::QProblemStatus s)
                {
                    switch(s)
                    {
                        case qpOASES::QPS_NOTINITIALISED:        return "NotInitialised";
                        case qpOASES::QPS_PREPARINGAUXILIARYQP:  return "PreparingAuxiliaryQP";
                        case qpOASES::QPS_AUXILIARYQPSOLVED:     return "AuxiliaryQPSolved";
                        case qpOASES::QPS_PERFORMINGHOMOTOPY:    return "PerformingHomotopy";
                        case qpOASES::QPS_HOMOTOPYQPSOLVED:      return "HomotopyQPSolved";
                        case qpOASES::QPS_SOLVED:                return "Solved";
                        default:                                 return "Unknown";
                    }
                }

                static const char* returnValueToString(qpOASES::returnValue r)
                {
                    switch(r)
                    {
                        case qpOASES::SUCCESSFUL_RETURN:                       return "SuccessfulReturn";
                        case qpOASES::RET_MAX_NWSR_REACHED:                    return "MaxNwsrReached";
                        case qpOASES::RET_INIT_FAILED:                         return "InitFailed";
                        case qpOASES::RET_INIT_FAILED_INFEASIBILITY:           return "InitFailedInfeasibility";
                        case qpOASES::RET_INIT_FAILED_UNBOUNDEDNESS:           return "InitFailedUnboundedness";
                        case qpOASES::RET_QP_INFEASIBLE:                       return "QPInfeasible";
                        case qpOASES::RET_QP_UNBOUNDED:                        return "QPUnbounded";
                        case qpOASES::RET_QP_NOT_SOLVED:                       return "QPNotSolved";
                        case qpOASES::RET_HOTSTART_FAILED:                     return "HotstartFailed";
                        case qpOASES::RET_HOTSTART_FAILED_AS_QP_NOT_INITIALISED: return "HotstartFailedAsQPNotInitialised";
                        case qpOASES::RET_ENSURELI_FAILED:                     return "EnsureLIFailed";
                        default:                                              return "OtherError";
                    }
                }

                std::unique_ptr<qpOASES::SQProblem> solver_; // Persistent solver instance to avoid re-init
                qpOASES::QProblemStatus qp_status_;          // Status of the most recent solve
                bool solver_initialized_;                    // True if init()'d at least once for current dims
                int  nV_ = -1;                               // Cached variable count
                int  nC_ = -1;                               // Cached general-constraint count

                VectorXd last_primal_;                       // Primal solution from previous solve (warm start)
                VectorXd last_dual_;                         // Dual solution from previous solve (warm start)
                bool warm_start_ready_;                      // True if warm start data is available
        };
    } // namespace QP
} // namespace drc

#endif // DRC_USE_QPOASES
