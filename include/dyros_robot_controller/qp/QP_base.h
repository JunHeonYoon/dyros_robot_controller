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
#include <Eigen/Dense>
#include <string>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <memory>

#include "dyros_robot_controller/qp/backend.h"

using namespace Eigen;

namespace drc
{
    namespace QP
    {
        // Parameters of the QP formulations. Edit the values here.
        static constexpr double QP_TIME_LIMIT                   = 3e-4;   // time limit of one QP of OSQP and qpOASES [s]

        // Parameters of the QPIK and the HQPIK, whose constraints have slack variables.
        static constexpr double CBF_ALPHA                       = 100.0;  // decay rate of the CBF constraints
        static constexpr double COLLISION_MARGIN                = 0.01;   // minimum distance between the links [m]
        static constexpr double JOINT_LIMIT_MARGIN              = 0.05;   // margin on each side of the joint limits, ratio of the joint range
        static constexpr double MANIPULATOR_SLACK_WEIGHT        = 100.0;  // weight of the slack variables, manipulator
        static constexpr double MOBILE_MANIPULATOR_SLACK_WEIGHT = 1000.0; // weight of the slack variables, mobile manipulator

        // Parameters of the QPID, the HQPID and the backup CBF, whose constraints have no slack variables.
        static constexpr double HOCBF_ALPHA                     = 15.0;   // decay rate of the CBF constraints of the QPID and the HQPID
        static constexpr double MIN_DISTANCE                    = 0.005;  // minimum distance between the links [m]
        static constexpr double MIN_MANIPULABILITY              = 0.03;   // minimum manipulability
        static constexpr double MIN_JOINT_LIMIT_DISTANCE        = 0.01;   // minimum distance to the joint position limits [rad]
        static constexpr double INPUT_CHANGE_WEIGHT             = 10.0;   // weight of the change of the input from the last call
        static constexpr double BACKUP_CBF_KAPPA                = 15.0;   // class K function of the backup CBF, alpha(h) = kappa * h
        static constexpr double BACKUP_POLICY_GAIN              = 3.0;    // gain of the backup policy, pi_b: eta_dot = Sat(-k_b * eta)

        /**
         * @brief Base class for QP solver.
         *
         * This class provides a framework for setting up and solving QP problems.
         * It includes methods for setting the size of the QP, defining cost functions,
         * constraints, and solving the QP problem. The numerical solve is delegated to
         * a pluggable backend (OSQP, qpOASES or DAQP) selected via setSolverType().
         */
        class QPBase
        {
            public:
                /**
                 * @brief Constructor.
                 * @param solver (SolverType) Backend to solve with. Defaults to
                 *               SolverType::DAQP; pass SolverType::OSQP or SolverType::QPOASES for the others.
                 *
                 * If the requested backend was not compiled into this build, another one
                 * is used instead and a warning is emitted — OSQP or qpOASES is guaranteed to
                 * exist, since CMake fails the configure step when neither is found.
                 */
                explicit QPBase(SolverType solver = SolverType::DAQP)
                {
                    setSolverType(solver);
                }
                virtual ~QPBase() = default;
                /**
                 * @brief Select the underlying QP solver backend.
                 * @param solver (SolverType) SolverType::OSQP, SolverType::QPOASES or SolverType::DAQP.
                 *
                 * Switching the backend instantiates the corresponding solver so the next
                 * solveQP() call performs a clean (cold-started) setup. Requesting a backend
                 * that was not compiled in falls back to one that was, with a warning.
                 */
                void setSolverType(SolverType solver)
                {
                    if (!isSolverAvailable(solver))
                    {
                        const SolverType fallback =
                            (solver != SolverType::QPOASES && isSolverAvailable(SolverType::QPOASES))
                                ? SolverType::QPOASES : SolverType::OSQP;
                        std::cerr << "[QP] WARNING: '" << toString(solver)
                                  << "' backend was not compiled into this build; using '"
                                  << toString(fallback) << "' instead" << std::endl;
                        solver = fallback;
                    }

                    if (backend_ && solver_type_ == solver) return;
                    solver_type_ = solver;
                    backend_ = makeSolverBackend(solver);
                }
                /**
                 * @brief Select the underlying QP solver backend by name.
                 * @param solver_name (std::string) "osqp", "qpoases" or "daqp" (case-insensitive).
                 *
                 * An unrecognised name leaves the current backend untouched.
                 */
                void setSolverType(const std::string &solver_name)
                {
                    SolverType parsed;
                    if (solverTypeFromString(solver_name, parsed))
                    {
                        setSolverType(parsed);
                    }
                    else
                    {
                        std::cerr << "[QP] WARNING: unknown solver type '" << solver_name
                                  << "', keeping current backend" << std::endl;
                    }
                }
                /**
                 * @brief Currently selected backend.
                 */
                SolverType solverType() const { return solver_type_; }
                /**
                 * @brief Name of the currently selected backend ("osqp" / "qpoases" / "daqp").
                 */
                const char* solverName() const { return backend_ ? backend_->name() : "none"; }
                /**
                 * @brief Set the size and initialize each variables of the QP problem.
                 * @param nx      (int) Number of decision variables.
                 * @param nbc     (int) Number of bound constraints.
                 * @param nineqc  (int) Number of inequality constraints.
                 * @param neqc    (int) Number of equality constraints.
                 */
                void setQPsize(const int &nx, const int&nbc, const int &nineqc, const int &neqc)
                {
                    assert(nbc == nx || nbc == 0);

                    if (backend_) backend_->reset();

                    nx_ = nx;
                    nbc_ = nbc;
                    nineqc_ = nineqc;
                    neqc_ = neqc;
                    nc_ = nineqc_ + neqc_+ nbc_ ;

                    P_ds_.setZero(nx_, nx_);
                    q_ds_.setZero(nx_);

                    A_ineq_ds_.setZero(nineqc_, nx_);
                    l_ineq_ds_.setConstant(nineqc_,-DRC_QP_INFTY);
                    u_ineq_ds_.setConstant(nineqc_,DRC_QP_INFTY);

                    l_bound_ds_.setConstant(nbc_,-DRC_QP_INFTY);
                    u_bound_ds_.setConstant(nbc_,DRC_QP_INFTY);

                    A_eq_ds_.setZero(neqc_, nx_);
                    b_eq_ds_.setZero(neqc_);

                    A_ds_.setZero(nc_, nx_);
                    l_ds_.setConstant(nc_,-DRC_QP_INFTY);
                    u_ds_.setConstant(nc_,DRC_QP_INFTY);

                    time_status_.setZero();
                }
                /**
                 * @brief Solve the QP problem.
                 * @param sol          (Eigen::MatrixXd) Output solution matrix.
                 * @param time_status  (TimeDuration) Output time durations structure for the QP solving process.
                 * @return (bool) True if the QP was solved successfully.
                 */
                bool solveQP(MatrixXd &sol, TimeDuration &time_status)
                {
                    timer_.reset();
                    setCost();
                    time_status.set_cost = timer_.elapsedAndReset();
                    if(nbc_ != 0) setBoundConstraint();
                    time_status.set_bound = timer_.elapsedAndReset();
                    if(nineqc_ != 0) setIneqConstraint();
                    time_status.set_ineq = timer_.elapsedAndReset();
                    if(neqc_ != 0) setEqConstraint();
                    time_status.set_eq = timer_.elapsedAndReset();
                    setConstraint();
                    time_status.set_constraint = timer_.elapsedAndReset();
                    time_status.set_qp = time_status.set_cost + time_status.set_bound + time_status.set_ineq + time_status.set_eq + time_status.set_constraint;
                    // std::cout << "P:\n" << P_ds_<<std::endl;
                    // std::cout << "q: " << q_ds_.transpose()<<std::endl;
                    // std::cout << "l: " << l_ds_.transpose()<<std::endl;
                    // std::cout << "u: " << u_ds_.transpose()<<std::endl;
                    // std::cout << "A:\n " << A_ds_ << std::endl;
                    /*
                    min   1/2 x' P x + q' x
                    x

                    subject to
                    l <= A x <= u

                    with :
                    P sparse (nx x nx) positive definite
                    q dense  (nx x 1)
                    A sparse (nc x n)
                    l dense (nc x 1)
                    u dense (nc x 1)
                    */
                    P_ds_ = 0.5 * (P_ds_ + P_ds_.transpose()).eval();
                    if (!P_ds_.allFinite() || !q_ds_.allFinite() ||
                        !A_ds_.allFinite() || !l_ds_.allFinite() || !u_ds_.allFinite())
                    {
                        std::cerr << "[QP] FAILED: NaN/Inf in QP matrices"
                                  << " P=" << !P_ds_.allFinite()
                                  << " q=" << !q_ds_.allFinite()
                                  << " A=" << !A_ds_.allFinite()
                                  << " l=" << !l_ds_.allFinite()
                                  << " u=" << !u_ds_.allFinite() << std::endl;
                        if (backend_) backend_->reset();
                        return false;
                    }

                    if (!backend_)
                    {
                        std::cerr << "[QP] FAILED: no QP backend selected" << std::endl;
                        return false;
                    }

                    QPData data;
                    data.nx = nx_; data.nbc = nbc_; data.nineqc = nineqc_;
                    data.neqc = neqc_; data.nc = nc_;
                    data.P = &P_ds_; data.q = &q_ds_;
                    data.A = &A_ds_; data.l = &l_ds_; data.u = &u_ds_;
                    data.l_bound = &l_bound_ds_; data.u_bound = &u_bound_ds_;
                    data.time_limit = time_limit_;

                    return backend_->solve(data, sol, time_status, timer_);
                }

            private:
                /**
                 * @brief Set the cost function for the QP problem.
                 */
                virtual void setCost() = 0;
                /**
                 * @brief Set the bound constraints such as control input limits for the QP problem.
                 */
                virtual void setBoundConstraint() = 0;
                /**
                 * @brief Set the inequality constraints such as joint angle limits for the QP problem.
                 */
                virtual void setIneqConstraint() = 0;
                /**
                 * @brief Set the equality constraints such as equations of motion for the QP problem.
                 */
                virtual void setEqConstraint() = 0;
                /**
                 * @brief Cumulate constraints to solve the QP problem.
                 */
                void setConstraint()
                {
                    // Bound Constraint
                    if(nbc_ != 0)
                    {
                        A_ds_.block(0,0,nbc_,nx_).setIdentity();
                        l_ds_.segment(0,nbc_) = l_bound_ds_;
                        u_ds_.segment(0,nbc_) = u_bound_ds_;
                    }

                    // Ineqaulity Constraint
                    if(nineqc_ != 0)
                    {
                        A_ds_.block(nbc_,0,nineqc_,nx_) = A_ineq_ds_;
                        l_ds_.segment(nbc_,nineqc_) = l_ineq_ds_;
                        u_ds_.segment(nbc_,nineqc_) = u_ineq_ds_;
                    }

                    // Eqaulity Constraint
                    if(neqc_ != 0)
                    {
                        A_ds_.block(nbc_+nineqc_,0,neqc_,nx_) = A_eq_ds_;
                        l_ds_.segment(nbc_+nineqc_,neqc_) = b_eq_ds_;
                        u_ds_.segment(nbc_+nineqc_,neqc_) = b_eq_ds_;
                    }
                }

            protected:
                int nx_;     // number of decision variables
                int nc_;     // number of constraints (ineq + bound + eq)
                int nbc_;    // number of bound constraints
                int nineqc_; // number of inequality constraints
                int neqc_;   // number of equality constraints

                MatrixXd P_ds_;                 // Hessian matrix
                VectorXd q_ds_;                 // Gradient vector

                MatrixXd A_ds_;                 // Constraint matrix
                VectorXd l_ds_;                 // Lower bounds for constraints
                VectorXd u_ds_;                 // Upper bounds for constraints

                MatrixXd A_ineq_ds_;            // Inequality constraint matrix
                VectorXd l_ineq_ds_;            // Lower bounds for inequality constraints
                VectorXd u_ineq_ds_;            // Upper bounds for inequality constraints

                VectorXd l_bound_ds_;           // Lower bounds for bound constraints
                VectorXd u_bound_ds_;           // Upper bounds for bound constraints

                MatrixXd A_eq_ds_;              // Equality constraint matrix
                VectorXd b_eq_ds_;              // Bounds for equality constraints

                SuhanBenchmark timer_;          // Timer for benchmarking
                TimeDuration time_status_;      // Time durations structure for the QP solving process

                SolverType solver_type_ = SolverType::OSQP; // Selected QP backend (OSQP / qpOASES / DAQP)
                double time_limit_ = QP_TIME_LIMIT;      // Per-solve time budget [s] of OSQP and qpOASES
                std::unique_ptr<QPSolverBackend> backend_; // Active solver backend
        };
    } // namespace QP
} // namespace drc
