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
#include <algorithm>
#include <cctype>
#include <memory>
#include <string>

#include "suhan_benchmark.h"

using namespace Eigen;

namespace drc
{
    namespace QP
    {
        /**
         * @brief Selectable QP solver backend.
         */
        enum class SolverType { OSQP, QPOASES, DAQP };


        /**
         * @brief Whether a backend was compiled into this build.
         *
         * The backends are optional at configure time: CMake enables each one
         * depending on what it found, and requires OSQP or qpOASES. Code that
         * lets the user pick a backend must consult this before instantiating one.
         *
         * Answered by the library rather than by a macro the consumer can see: the
         * solver libraries are private to this build (see makeSolverBackend below),
         * so which ones exist is not something a consumer's compile can know.
         * @param type (SolverType) Backend to test.
         * @return (bool) True if that backend is available in this build.
         */
        bool isSolverAvailable(SolverType type);

        /**
         * @brief Lower-case name of a backend ("osqp" / "qpoases" / "daqp").
         */
        inline const char* toString(SolverType type)
        {
            return (type == SolverType::OSQP) ? "osqp" : (type == SolverType::QPOASES) ? "qpoases" : "daqp";
        }

        /**
         * @brief Parse a backend name, case-insensitively.
         * @param name (std::string) "osqp", "qpoases" or "daqp".
         * @param out  (SolverType) Set to the parsed value on success, untouched otherwise.
         * @return (bool) True if the name was recognised.
         */
        inline bool solverTypeFromString(const std::string &name, SolverType &out)
        {
            std::string lowered = name;
            std::transform(lowered.begin(), lowered.end(), lowered.begin(),
                           [](unsigned char c){ return static_cast<char>(std::tolower(c)); });

            if (lowered == "osqp")    { out = SolverType::OSQP;    return true; }
            if (lowered == "qpoases") { out = SolverType::QPOASES; return true; }
            if (lowered == "daqp")    { out = SolverType::DAQP;    return true; }
            return false;
        }

        /**
         * @brief Backend-independent "infinite" bound used when a constraint is one-sided.
         *        Large enough for both OSQP (OSQP_INFTY = 1e30) and qpOASES (clamped to INFTY).
         */
        static constexpr double DRC_QP_INFTY = 1e30;

        /**
         * @brief Struct to hold time durations for various stages of the QP solving process.
         */
        struct TimeDuration
        {
            double total;           // Total time taken for the entire getOptJoint(Vel) call.
            double set_qp;          // Time taken to set up the QP problem.(set_cost + set_bound + set_ineq + set_eq + set_constraint)
            double set_cost;        // Time taken to set the cost function.
            double set_bound;       // Time taken to set the bound constraints.
            double set_ineq;        // Time taken to set the inequality constraints.
            double set_eq;          // Time taken to set equality constraints.
            double set_constraint;  // Time taken to set constraints. (bound, inequality, equality)
            double set_solver;      // Time taken to set the solver.
            double solve_qp;        // Time taken to solve the QP problem.
            /**
             * @brief Set all time durations to zero.
             */
            void setZero()
            {
                total = 0;
                set_qp = 0;
                set_cost = 0;
                set_bound = 0;
                set_ineq = 0;
                set_eq = 0;
                set_constraint = 0;
                set_solver = 0;
                solve_qp = 0;
            }
        };

        /**
         * @brief Assembled QP problem handed to a solver backend.
         *
         * The standard form is:
         *     min  1/2 x' P x + q' x
         *      x
         *     s.t. l <= A x <= u
         *
         * where A/l/u stack the constraints as [bound; inequality; equality] rows.
         * Solvers that treat simple variable bounds specially (e.g. qpOASES) can use
         * l_bound/u_bound directly instead of the leading bound rows of A.
         * All pointers are owned by QPBase and remain valid for the duration of solve().
         */
        struct QPData
        {
            int nx     = 0;   // number of decision variables
            int nbc    = 0;   // number of bound constraints (0 or nx)
            int nineqc = 0;   // number of inequality constraints
            int neqc   = 0;   // number of equality constraints
            int nc     = 0;   // total constraints (bound + ineq + eq)

            const MatrixXd* P = nullptr;   // Hessian (nx x nx)
            const VectorXd* q = nullptr;   // Gradient (nx)
            const MatrixXd* A = nullptr;   // Stacked constraint matrix (nc x nx)
            const VectorXd* l = nullptr;   // Stacked lower bounds (nc)
            const VectorXd* u = nullptr;   // Stacked upper bounds (nc)

            const VectorXd* l_bound = nullptr;  // Variable lower bounds (nbc)
            const VectorXd* u_bound = nullptr;  // Variable upper bounds (nbc)

            double time_limit = 3e-4;      // Per-solve time budget [s]
        };

        /**
         * @brief Abstract interface implemented by each concrete QP solver backend.
         */
        class QPSolverBackend
        {
            public:
                virtual ~QPSolverBackend() = default;
                /**
                 * @brief Human-readable backend name (e.g. "osqp", "qpoases").
                 */
                virtual const char* name() const = 0;
                /**
                 * @brief Drop any cached solver/warm-start state so the next solve cold-starts.
                 *        Called when the problem size changes or the backend is switched.
                 */
                virtual void reset() = 0;
                /**
                 * @brief Solve the assembled QP.
                 * @param d      (QPData) Problem data (already validated for finiteness).
                 * @param sol    (MatrixXd) Output primal solution (nx x 1).
                 * @param ts     (TimeDuration) Filled with set_solver and solve_qp timings.
                 * @param timer  (SuhanBenchmark) Running timer owned by QPBase, used for timings.
                 * @return (bool) True on success (including best-effort on time/iteration limit).
                 */
                virtual bool solve(const QPData &d, MatrixXd &sol,
                                   TimeDuration &ts, SuhanBenchmark &timer) = 0;
        };

        /**
         * @brief Construct the concrete backend for a solver type.
         * @param type (SolverType) Backend to instantiate.
         * @return (std::unique_ptr<QPSolverBackend>) The backend, or nullptr if that
         *         one was not compiled into this build.
         *
         * The concrete classes live inside libdyros_robot_controller.so and are never
         * named in a public header, because naming them would mean including
         * <OsqpEigen/OsqpEigen.h> or <qpOASES.hpp> here. Those libraries are linked
         * in statically and hidden by the linker version script, so this factory is
         * the only way across the boundary — and the only thing a consumer needs,
         * since everything it does with the result goes through QPSolverBackend's
         * Eigen-only interface.
         */
        std::unique_ptr<QPSolverBackend> makeSolverBackend(SolverType type);
    } // namespace QP
} // namespace drc
