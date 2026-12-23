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
#include "dyros_robot_controller/qp/QP_base.h"
#include "dyros_robot_controller/mobile_manipulator/robot_data.h"
#include "math_type_define.h"
#include <map>
#include <vector>
#include <memory>
#include <stdexcept>
#include <string>

namespace drc
{
    namespace MobileManipulator
    {
        /**
         * @brief Precomputed shared inequality constraint data passed to every HQPID level.
         *
         * Computed once per HQP cycle in HQPID::computeSharedConstraints() and shared
         * across all priority levels.
         *
         * A has (nshared × eta_dof) columns covering only the eta_dot decision variables,
         * eta = [qdot_mani; v_x, v_y, w] without v_y for the differential drive.
         * Inactive rows have l = -QP::DRC_QP_INFTY, u = +QP::DRC_QP_INFTY, A.row = 0.
         *
         * Row layout (nshared = 4*mani_dof + c + k + 4*b, c: number of vertex pairs of the collision pairs, k: number of task links, b: number of base velocities of the drive):
         *
         *   ```
         *   [0,           mani_dof)  : q_mani_min CBF  — 2nd-order: qddot_mani >= -(2a)*qdot_mani - a^2*(q_mani - q_mani_min)
         *   [mani_dof,  2*mani_dof)  : q_mani_max CBF  — 2nd-order: -qddot_mani >= +(2a)*qdot_mani - a^2*(q_mani_max - q_mani)
         *   [2*mani_dof, 3*mani_dof) : qdot_mani_min CBF — 1st-order: qddot_mani >= -a*(qdot_mani - qdot_mani_min)
         *   [3*mani_dof, 4*mani_dof) : qdot_mani_max CBF — 1st-order: -qddot_mani >= -a*(qdot_mani_max - qdot_mani)
         *   [4*mani_dof, 4*mani_dof+c) : self-collision CBF — 2nd-order
         *   [4*mani_dof+c, 4*mani_dof+c+k) : singularity CBF — 2nd-order, one per task link
         *   [4*mani_dof+c+k,     4*mani_dof+c+k+b)   : base_vel_min CBF — 1st-order: base acceleration >= -a*(v_base - v_min)
         *   [4*mani_dof+c+k+b,   4*mani_dof+c+k+2*b) : base_vel_max CBF — 1st-order: -base acceleration >= -a*(v_max - v_base)
         *   [4*mani_dof+c+k+2*b, 4*mani_dof+c+k+3*b) : base_acc_min     — limit: base acceleration >= -acc_limit
         *   [4*mani_dof+c+k+3*b, 4*mani_dof+c+k+4*b) : base_acc_max     — limit: -base acceleration >= -acc_limit
         *   ```
         */
        struct SharedIneqDataID
        {
            MatrixXd A;  // (nshared × eta_dof): eta_dot columns only
            VectorXd l;  // (nshared): lower bounds
            VectorXd u;  // (nshared): upper bounds
            // model at the current state
            VectorXd eta;        // (qdot_mani, base velocity)
            MatrixXd S_eta;      // qdot_actuated = S_eta * eta
            VectorXd S_dot_eta;  // qddot = S * S_eta * eta_dot + S_dot_eta
            MatrixXd M_tilda;    // torque_mani = M_tilda * eta_dot + g_tilda
            VectorXd g_tilda;
        };

        /**
         * @brief QP subproblem for one priority level of the Hierarchical QP ID solver (MobileManipulator).
         *
         * Inherits from QPBase. Each instance handles exactly one priority level.
         *
         *   ```
         *   Decision variables: [eta_dot(eta_dof), torque(mani_dof)]
         *     → nx = eta_dof + mani_dof
         *
         *   Cost:
         *     Σ||J_i_tilda*eta_dot + J_i_tilda_dot*eta − xddot_des_i||²_Wi
         *     + ||eta_dot||²_Wacc
         *     + ||dt*eta_dot + eta||²_Wvel
         *
         *   Equality:
         *     Dynamics:        M_tilda·eta_dot − torque = −g_tilda
         *     Higher-priority: J_eq_tilda·eta_dot = v_eq  (v_eq = J_eq_tilda·etadot_ref)
         *
         *   Inequality: shared precomputed constraints supplied by HQPID (eta_dot columns)
         *   Bound:      manipulator acceleration limits and manipulator torque limits
         *   ```
         */
        class HQP_ID_base : public QP::QPBase
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW

                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<MobileManipulator::RobotData>) Shared pointer to the RobotData class.
                 * @param dt (double) Control loop time step in seconds.
                 * @param neqc (int) Number of equality constraint rows from all higher-priority levels
                 *                   (= Σ 6 * tasks_per_level for levels 0..k-1).
                 * @param nshared_ineq (int) Number of shared inequality constraint rows supplied by HQPID.
                 * @param eta_dof (int) Size of eta supplied by HQPID.
                 * @param solver (QP::SolverType) QP backend to use. Defaults to
                 *               QP::SolverType::DAQP; pass QP::SolverType::OSQP or QP::SolverType::QPOASES for the others.
                 */
                HQP_ID_base(std::shared_ptr<MobileManipulator::RobotData> robot_data,
                             const double dt,
                             const int neqc,
                             const int nshared_ineq,
                             const int eta_dof,
                             QP::SolverType solver = QP::SolverType::DAQP);

                /**
                 * @brief Set the desired task space acceleration for each link.
                 * @param link_xddot_desired (std::map<std::string, Vector6d>) Desired task space acceleration (6D twist) per links.
                 */
                void setDesiredTaskAcc(const std::map<std::string, Vector6d>& link_xddot_desired);

                /**
                 * @brief Set the accumulated equality constraints from all higher-priority levels.
                 *        Must be called before getOptJoint() for every level with neqc > 0.
                 * @param J_eq (Eigen::MatrixXd) Stacked Jacobian rows (neqc × eta_dof).
                 * @param etadot_ref (Eigen::VectorXd) Optimal eta_dot from the most-recently solved level.
                 *                    The achieved task accelerations are computed as J_eq * etadot_ref.
                 */
                void setHigherPriorityConstraints(const MatrixXd& J_eq, const VectorXd& etadot_ref);

                /**
                 * @brief Supply precomputed shared inequality constraints.
                 * @param shared (SharedIneqDataID) Shared data whose row count must match nshared_ineq at construction.
                 */
                void setSharedIneqConstraints(const SharedIneqDataID& shared);

                /**
                 * @brief Set task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task space acceleration tracking for all the links.
                 */
                void setTrackingWeight(const Vector6d& w_tracking);

                /**
                 * @brief Set task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 */
                void setTrackingWeight(const std::map<std::string, Vector6d>& link_w_tracking);

                /**
                 * @brief Set actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as eta_dof.
                 */
                void setJointVelWeight(const Eigen::Ref<const VectorXd>& w_vel_damping) { w_vel_damping_ = w_vel_damping; }

                /**
                 * @brief Set actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as eta_dof.
                 */
                void setJointAccWeight(const Eigen::Ref<const VectorXd>& w_acc_damping) { w_acc_damping_ = w_acc_damping; }

                /**
                 * @brief Get the optimal eta_dot and manipulator torque by solving QP.
                 * @param opt_etadot (Eigen::VectorXd) Optimal eta_dot.
                 * @param opt_torque (Eigen::VectorXd) Optimal manipulator torques.
                 * @param time_status (TimeDuration) Output time durations structure for the QP solving process.
                 * @return (bool) True if the problem was solved successfully.
                 */
                bool getOptJoint(Eigen::Ref<VectorXd> opt_etadot,
                                 Eigen::Ref<VectorXd> opt_torque,
                                 QP::TimeDuration& time_status);

            private:
                /**
                 * @brief Struct to hold the indices of the QP variables and constraints.
                 */
                struct QPIndex
                {
                    // decision variables
                    int eta_dot_start,             eta_dot_size;
                    int torque_start,              torque_size;
                    // equality constraints
                    int con_dyn_start,    con_dyn_size;   // dynamics
                    int con_hp_start,     con_hp_size;    // higher-priority task accel
                    // inequality constraints
                    int con_shared_start, con_shared_size;
                } si_index_;

                std::shared_ptr<MobileManipulator::RobotData> robot_data_;  // Shared pointer to the robot data class.
                double dt_;                                                  // control time step size
                int eta_dof_;                                                // Size of eta
                int mani_dof_;                                               // Number of joints in the manipulator
                int mobi_dof_;                                               // Number of degrees of freedom in the mobile base
                int nshared_ineq_;

                std::map<std::string, Vector6d> link_xddot_desired_;  // Desired task acceleration per links

                MatrixXd J_eq_;  // stacked higher-priority Jacobians (neqc × eta_dof)
                VectorXd v_eq_;  // achieved task accels = J_eq_ * etadot_ref (neqc)

                SharedIneqDataID shared_ineq_;

                bool use_uniform_tracking_ = true;
                Vector6d w_tracking_;
                std::map<std::string, Vector6d> link_w_tracking_;

                VectorXd w_vel_damping_;  // weight for actuator velocity damping; || eta_dot*dt + eta ||
                VectorXd w_acc_damping_;  // weight for actuator acceleration damping; || eta_dot ||

                /**
                 * @brief Set the cost function which minimizes task space acceleration error.
                 *
                 *   ```
                 *         min      Σ_i || x_i_ddot_des - J_i_tilda*eta_dot - J_i_tilda_dot*eta ||_W1_i^2
                 *    [eta_dot,tau]   + || eta_dot ||_W2^2
                 *                    + || dt*eta_dot + eta ||_W3^2
                 *
                 *   =>    min        1/2 [ eta_dot ]^T * [ 2*Σ(J_i_tilda.T*W1_i*J_i_tilda) + 2*W2 + 2*dt^2*W3  0 ] * [ eta_dot ]
                 *    [eta_dot,tau]       [   tau   ]     [                               0                     0 ]   [   tau   ]
                 *
                 *                      + [ -2*Σ(J_i_tilda.T*W1_i*(x_i_ddot_des - J_i_tilda_dot*eta)) + 2*dt*W3*eta ].T * [ eta_dot ]
                 *                        [                                  0                                      ]     [   tau   ]
                 *   ```
                 */
                void setCost() override;
                /**
                 * @brief Set the bound constraint which limits the manipulator accelerations and the manipulator torque command;
                 *        the mobile base is unbounded here.
                 *
                 *   ```
                 *   subject to [ qddot_mani_min ] <= [ qddot_mani  ] <= [ qddot_mani_max ]
                 *              [    tau_min     ]    [ torque_mani ]    [    tau_max     ]
                 *   ```
                 */
                void setBoundConstraint() override;
                /**
                 * @brief Set inequality constraints for joint limits, singularity, self collision, and base motion limits.
                 *        Constraints are precomputed in HQPID::computeSharedConstraints() and applied here.
                 *
                 * 1st-order CBF condition: hdot(x) >= -a*h(x)
                 * 2nd-order CBF condition: hddot(x) >= -2*a*hdot(x) - a^2*h(x)
                 *
                 *  1. (2nd-order CBF) Manipulator joint angle limit:
                 *     h_p_min(q_mani) = q_mani - q_mani_min >= 0  ->  hdot = qdot_mani   ->  hddot = qddot_mani
                 *     h_p_max(q_mani) = q_mani_max - q_mani >= 0  ->  hdot = -qdot_mani  ->  hddot = -qddot_mani
                 *
                 *   ```
                 *   => subject to [  I_mani  0 ] * [ eta_dot ] >= [ -2*a*qdot_mani - a^2*(q_mani - q_mani_min) ]
                 *                 [ -I_mani  0 ]   [  torque ]    [  2*a*qdot_mani - a^2*(q_mani_max - q_mani) ]
                 *   ```
                 *
                 *  2. (1st-order CBF) Manipulator joint velocity limit:
                 *     h_v_min(qdot_mani) = qdot_mani - qdot_mani_min >= 0  ->  hdot = qddot_mani
                 *     h_v_max(qdot_mani) = qdot_mani_max - qdot_mani >= 0  ->  hdot = -qddot_mani
                 *
                 *   ```
                 *   => subject to [  I_mani  0 ] * [ eta_dot ] >= [ -a*(qdot_mani - qdot_mani_min) ]
                 *                 [ -I_mani  0 ]   [  torque ]    [ -a*(qdot_mani_max - qdot_mani) ]
                 *   ```
                 *
                 *  3. (2nd-order CBF) Singularity avoidance of every task link:
                 *     h_sing(q_mani) = manipulability(q_mani) - eps_sing_min >= 0
                 *
                 *  4. (2nd-order CBF) Self collision avoidance of every pair of vertices (active only when a valid distance gradient is available):
                 *     h_selcol(q_mani) = self_dist(q_mani) - eps_selcol_min >= 0
                 *     hdot_selcol = ∇_(q_mani) self_dist^T * qdot_mani
                 *     hddot_selcol = (∇_(q_mani) self_dist.T)dot * qdot_mani + ∇_(q_mani) self_dist.T * qddot_mani
                 *
                 *   ```
                 *   => subject to [ ∇_(q_mani) self_dist.T  0 ] * [ eta_dot ] >= [ -(∇_(q_mani) self_dist.T)dot*qdot_mani - 2*a*∇_(q_mani) self_dist.T*qdot_mani - a^2*(self_dist - eps_selcol_min) ]
                 *                                                 [  torque ]
                 *   ```
                 *
                 *  5. (1st-order CBF) Mobile base velocity limit:
                 *     h_vel(v_base) = (v_base - v_min, v_max - v_base) >= 0  ->  hdot = ±(base acceleration of eta_dot)
                 *
                 *   ```
                 *   => subject to [  I_base  0 ] * [ eta_dot ] >= [ -a*(v_base - v_min)  ]
                 *                 [ -I_base  0 ]   [  torque ]    [ -a*(v_max  - v_base) ]
                 *   ```
                 *
                 *  6. Mobile base acceleration limit:
                 *
                 *   ```
                 *   => subject to [  I_base  0 ] * [ eta_dot ] >= [ -acc_limit ]
                 *                 [ -I_base  0 ]   [  torque ]    [ -acc_limit ]
                 *   ```
                 */
                void setIneqConstraint() override;
                /**
                 * @brief Set the equality constraints which enforce dynamics and preserve all higher-priority task accelerations.
                 *
                 *   ```
                 *   subject to M_tilda * eta_dot + g_tilda = torque     (dynamics)
                 *              J_eq_tilda * eta_dot = v_eq              (higher-priority tasks)
                 *
                 *   => subject to [   M_tilda    -I ] * [ eta_dot ] = [ -g_tilda ]
                 *                 [ J_eq_tilda    0 ]   [  torque ]   [   v_eq   ]
                 *   ```
                 */
                void setEqConstraint() override;
        };

        /**
         * @brief Hierarchical QP Inverse Dynamics solver for mobile manipulators.
         *
         * Accepts a priority-ordered task hierarchy (std::vector<std::map<std::string, Vector6d>>).
         * For each priority level it:
         *   1. Solves a QP minimising the level's task-tracking error in acceleration space.
         *   2. Passes the achieved task accelerations of every solved level as strict equality
         *      constraints to all lower-priority levels, preserving higher-priority tasks.
         *
         * All inequality constraints (joint limits, velocity limits, collision, singularity,
         * base velocity/acceleration limits) are computed once per cycle via
         * computeSharedConstraints() and supplied to all levels.
         */
        class HQPID
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW

                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<MobileManipulator::RobotData>) Shared pointer to the RobotData class.
                 * @param dt (double) Control loop time step in seconds.
                 * @param solver (QP::SolverType) QP backend used by every priority
                 *               level. Defaults to QP::SolverType::DAQP.
                 */
                HQPID(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                      QP::SolverType solver = QP::SolverType::DAQP);

                /**
                 * @brief Select the QP backend used by every priority level.
                 * @param solver (QP::SolverType) QP::SolverType::DAQP, QP::SolverType::OSQP or QP::SolverType::QPOASES.
                 *
                 * Applies to the levels currently allocated and to any level rebuilt
                 * later when the task hierarchy changes.
                 */
                void setSolverType(QP::SolverType solver)
                {
                    qp_solver_ = solver;
                    for (auto &level : qp_levels_)
                        if (level) level->setSolverType(solver);
                }

                /**
                 * @brief Currently selected QP backend.
                 */
                QP::SolverType solverType() const { return qp_solver_; }

                /**
                 * @brief Set task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task space acceleration tracking for all the links in the URDF.
                 */
                void setTrackingWeight(const Vector6d& w_tracking)
                {
                    uniform_w_tracking_   = w_tracking;
                    use_uniform_tracking_ = true;
                }

                /**
                 * @brief Set task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 */
                void setTrackingWeight(const std::map<std::string, Vector6d>& link_w_tracking)
                {
                    link_w_tracking_      = link_w_tracking;
                    use_uniform_tracking_ = false;
                }

                /**
                 * @brief Set actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setJointVelWeight(const Eigen::Ref<const VectorXd>& w_vel_damping)
                {
                    if(w_vel_damping.size() != mani_dof_+3) throw std::invalid_argument("HQPID: w_vel_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
                    w_vel_damping_ = w_vel_damping;
                }

                /**
                 * @brief Set actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setJointAccWeight(const Eigen::Ref<const VectorXd>& w_acc_damping)
                {
                    if(w_acc_damping.size() != mani_dof_+3) throw std::invalid_argument("HQPID: w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
                    w_acc_damping_ = w_acc_damping;
                }

                /**
                 * @brief Set the weight vectors for the cost terms.
                 * @param w_tracking (Vector6d) Weight for task space acceleration tracking for all the links in the URDF.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setWeight(const Vector6d& w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping) { setTrackingWeight(w_tracking); setJointVelWeight(w_vel_damping); setJointAccWeight(w_acc_damping); }

                /**
                 * @brief Set the weight vectors for the cost terms.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setWeight(const std::map<std::string, Vector6d>& link_w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping) { setTrackingWeight(link_w_tracking); setJointVelWeight(w_vel_damping); setJointAccWeight(w_acc_damping); }

                /**
                 * @brief Set the desired task space acceleration for each link.
                 * @param tasks (std::vector<std::map<std::string, Vector6d>>) Priority-ordered task hierarchy
                 *   (index 0 = highest priority). Each element is one priority level: a map from
                 *   link_name to desired 6D task acceleration [ax,ay,az,αx,αy,αz].
                 *
                 *   ```cpp
                 *   tasks[0] = { {"link7", xddot_ee} };    // level 0 (highest): end-effector acceleration
                 *   tasks[1] = { {"link3", xddot_elbow} }; // level 1 (lower):   elbow acceleration
                 *   ```
                 */
                void setDesiredTaskAcc(const std::vector<std::map<std::string, Vector6d>>& tasks);

                /**
                 * @brief Get the optimal actuator acceleration and torque by solving QP hierarchically.
                 * @param opt_etadot (Eigen::VectorXd) Optimal actuator accelerations.
                 * @param opt_torque (Eigen::VectorXd) Optimal actuator torques; zero for the mobile base.
                 * @param time_status (TimeDuration) Aggregated timing output (sum of all level timings).
                 * @return (bool) True if every level was solved successfully.
                 */
                bool getOptJoint(Eigen::Ref<VectorXd> opt_etadot, Eigen::Ref<VectorXd> opt_torque, QP::TimeDuration& time_status);

            private:
                /**
                 * @brief Struct to hold the row indices and sizes within SharedIneqDataID.
                 *        To add a new constraint type: add start/size fields here,
                 *        initialize them in the constructor, and implement the rows
                 *        in computeSharedConstraints().
                 */
                struct SharedIneqIndex
                {
                    int con_q_mani_min_start,    con_q_mani_min_size;    // joint position lower-limit CBF (2nd order)
                    int con_q_mani_max_start,    con_q_mani_max_size;    // joint position upper-limit CBF (2nd order)
                    int con_qdot_mani_min_start, con_qdot_mani_min_size; // joint velocity lower-limit CBF (1st order)
                    int con_qdot_mani_max_start, con_qdot_mani_max_size; // joint velocity upper-limit CBF (1st order)
                    int con_sel_col_start,       con_sel_col_size;       // self-collision CBF (2nd order)
                    int con_sing_start,          con_sing_size;          // singularity CBF (2nd order), one per task link
                    int con_base_vel_min_start,  con_base_vel_min_size;  // mobile base velocity lower CBF (1st order)
                    int con_base_vel_max_start,  con_base_vel_max_size;  // mobile base velocity upper CBF (1st order)
                    int con_base_acc_min_start,  con_base_acc_min_size;  // mobile base acceleration lower limit
                    int con_base_acc_max_start,  con_base_acc_max_size;  // mobile base acceleration upper limit
                } si_index_;

                std::shared_ptr<MobileManipulator::RobotData> robot_data_;  // Shared pointer to the robot data class.
                double dt_;                                                  // control time step size
                int    actuator_dof_;                                        // Number of actuators in the mobile manipulator
                int    mani_dof_;                                            // Number of joints in the manipulator
                int    mobi_dof_;                                            // Number of degrees of freedom in the mobile base
                int    eta_dof_;                                             // Size of eta
                std::vector<int> eta_idx_;                                   // eta = [qdot_mani; v_x, v_y, w](eta_idx_), without v_y for the differential drive
                int    nshared_ineq_;  // total shared inequality rows = sum of si_index_ sizes

                std::vector<std::unique_ptr<HQP_ID_base>> qp_levels_;
                QP::SolverType qp_solver_ = QP::SolverType::DAQP; // backend handed to every level
                std::vector<int> task_structure_;  // task count per level; change detection
                std::vector<std::map<std::string, Vector6d>> tasks_;  // stored by setDesiredTaskAcc()

                bool use_uniform_tracking_ = true;
                Vector6d uniform_w_tracking_;
                std::map<std::string, Vector6d> link_w_tracking_;

                VectorXd w_vel_damping_;  // weight for actuator velocity damping; || eta_dot*dt + eta ||
                VectorXd w_acc_damping_;  // weight for actuator acceleration damping; || eta_dot ||

                Manipulator::AllPairDistResult dist_data_; // self collision distances of every pair of vertices

                /**
                 * @brief Compute SharedIneqDataID once per cycle.
                 *        Returns exactly nshared_ineq_ rows; inactive rows are trivial.
                 */
                SharedIneqDataID computeSharedConstraints();

                /**
                 * @brief (Re)create all HQP_ID_base level instances to match the given hierarchy.
                 *        Called automatically when task_structure_ changes.
                 * @param tasks (std::vector<std::map<std::string, Vector6d>>) Same hierarchy as setDesiredTaskAcc().
                 */
                void initializeLevels(const std::vector<std::map<std::string, Vector6d>>& tasks);
        };

    } // namespace MobileManipulator
} // namespace drc
