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
//  INTERNAL HEADER — deliberately not installed (see qpoases_backend.h).
// ============================================================================

#pragma once
#include <cstdlib>
#include <vector>

#ifdef DRC_USE_DAQP

#include <algorithm>
#include <iostream>

extern "C" {
#include <daqp/api.h>
#include <daqp/constants.h>
#include <daqp/types.h>
#include <daqp/utils.h>
}
#include "dyros_robot_controller/qp/backend.h"

namespace drc
{
    namespace QP
    {
        /**
         * @brief DAQP solver backend (Arnström, Bemporad and Axehill, IEEE TAC 2022).
         *
         * A dual active-set method: every solve starts from the unconstrained minimiser and adds the
         * constraints it needs, so its work grows with the number of active constraints rather than with
         * how far the active set moved since the previous solve. Equality rows (and variables whose two
         * bounds coincide) are immutable members of the working set and are eliminated inside the solver
         * (eq_reduction), which leaves the problem the caller writes unchanged. A singular Hessian is
         * handled by DAQP's proximal-point iterations.
         *
         * Simple bounds (nbc == nx) are passed as DAQP's simple bounds; the inequality and equality rows
         * that follow them in the stacked A are passed as general constraints.
         */
        class DaqpBackend : public QPSolverBackend
        {
            public:
                DaqpBackend() = default;
                // Nothing is written from solve(), which runs inside a control update; what went wrong is
                // reported once, when the backend is destroyed.
                ~DaqpBackend() override
                {
                    release();
                    if (setup_failures_ > 0 || other_exits_ > 0)
                        std::cerr << "[QP] DAQP: " << setup_failures_ << " setups failed, " << other_exits_
                                  << " solves ended other than optimal or infeasible" << std::endl;
                }

                const char* name() const override { return "daqp"; }

                void reset() override { release(); }

                bool solve(const QPData &d, MatrixXd &sol,
                           TimeDuration &ts, SuhanBenchmark &timer) override
                {
                    const int n = d.nx;
                    const bool simple = (d.nbc == d.nx);
                    const int ms = simple ? n : 0;
                    const int first_row = simple ? d.nbc : 0;
                    const int rows = simple ? d.nineqc + d.neqc : d.nc;
                    const int m = ms + rows;

                    H_.resize(static_cast<size_t>(n) * n);
                    Eigen::Map<Matrix<double, Dynamic, Dynamic, RowMajor>>(H_.data(), n, n) = *d.P;
                    f_.assign(d.q->data(), d.q->data() + n);
                    A_.resize(static_cast<size_t>(rows) * n);
                    Eigen::Map<Matrix<double, Dynamic, Dynamic, RowMajor>>(A_.data(), rows, n) =
                        d.A->block(first_row, 0, rows, n);
                    bu_.resize(m); bl_.resize(m); sense_.assign(m, 0);
                    auto clip = [](double v) { return std::clamp(v, -DAQP_INF, DAQP_INF); };
                    for (int i = 0; i < ms; ++i)
                    {
                        bl_[i] = clip((*d.l_bound)(i)); bu_[i] = clip((*d.u_bound)(i));
                    }
                    for (int r = 0; r < rows; ++r)
                    {
                        bl_[ms + r] = clip((*d.l)(first_row + r)); bu_[ms + r] = clip((*d.u)(first_row + r));
                    }
                    // equalities -- the equality rows, and any bound or row whose two sides coincide -- are
                    // immutable members of the working set; everything else starts inactive (a cold start)
                    for (int i = 0; i < m; ++i)
                        if (bl_[i] == bu_[i]) sense_[i] = DAQP_ACTIVE | DAQP_IMMUTABLE;

                    // A bound pair that is empty, or a row with no coefficients whose bounds exclude zero, makes the QP
                    // infeasible. DAQP reports both from its setup and releases its workspace on the way out, so a run
                    // of infeasible QPs would allocate the workspace anew at every solve; they are answered here with
                    // DAQP's own test and tolerance, and the workspace is kept.
                    for (int i = 0; i < m; ++i)
                    {
                        if (bl_[i] > bu_[i] + DAQP_DEFAULT_PRIM_TOL) { ts.set_solver = timer.elapsedAndReset(); return false; }
                        if (i < ms) continue;
                        if (bl_[i] <= DAQP_DEFAULT_ZERO_TOL && bu_[i] >= -DAQP_DEFAULT_ZERO_TOL) continue;
                        const double* row = A_.data() + static_cast<size_t>(i - ms) * n;
                        if (std::all_of(row, row + n, [](double v) { return v == 0.0; }))
                        {
                            ts.set_solver = timer.elapsedAndReset();
                            return false;
                        }
                    }

                    DAQPProblem qp{};
                    qp.n = n; qp.m = m; qp.ms = ms; qp.H = H_.data(); qp.f = f_.data(); qp.A = A_.data();
                    qp.bupper = bu_.data(); qp.blower = bl_.data(); qp.sense = sense_.data();

                    if (!ready_ || n != n_ || m != m_ || ms != ms_)
                    {
                        release();
                        work_ = DAQPWorkspace{};
                        DAQPSettings* settings = static_cast<DAQPSettings*>(std::malloc(sizeof(DAQPSettings)));
                        daqp_default_settings(settings);
                        settings->eq_reduction = DAQP_EQ_REDUCTION_ON;
                        settings->time_limit = 0.0;   // no time limit
                        work_.settings = settings;
                        const int status = setup_daqp(&qp, &work_, nullptr);
                        if (status < 0)
                        {
                            ++setup_failures_;
                            release();
                            return false;
                        }
                        ready_ = true; n_ = n; m_ = m; ms_ = ms;
                        x_.resize(n); lam_.resize(m);
                    }
                    else
                    {
                        const int status = daqp_update_ldp(DAQP_UPDATE_Rinv | DAQP_UPDATE_M | DAQP_UPDATE_v
                                                           | DAQP_UPDATE_d | DAQP_UPDATE_sense
                                                           | DAQP_UPDATE_eliminate, &work_, &qp);
                        if (status < 0)
                        {
                            // the update found the QP infeasible (or ill-posed); it is not solved
                            if (status != DAQP_EXIT_INFEASIBLE) ++setup_failures_;
                            ts.set_solver = timer.elapsedAndReset();
                            return false;
                        }
                    }
                    ts.set_solver = timer.elapsedAndReset();

                    DAQPResult result{};
                    result.x = x_.data(); result.lam = lam_.data();
                    daqp_solve(&result, &work_);
                    ts.solve_qp = timer.elapsedAndReset();

                    if (result.exitflag != DAQP_EXIT_OPTIMAL && result.exitflag != DAQP_EXIT_SOFT_OPTIMAL)
                    {
                        if (result.exitflag != DAQP_EXIT_INFEASIBLE) ++other_exits_;
                        return false;
                    }
                    sol = Eigen::Map<VectorXd>(x_.data(), n);
                    if (!sol.allFinite()) return false;
                    return true;
                }

            private:
                void release()
                {
                    if (ready_) { free_daqp_workspace(&work_); free_daqp_ldp(&work_); }
                    ready_ = false; n_ = m_ = ms_ = -1;
                }

                DAQPWorkspace work_{};
                long setup_failures_ = 0, other_exits_ = 0;
                bool ready_ = false;
                int n_ = -1, m_ = -1, ms_ = -1;
                std::vector<double> H_, f_, A_, bu_, bl_, x_, lam_;
                std::vector<int> sense_;
        };
    } // namespace QP
} // namespace drc

#endif // DRC_USE_DAQP
