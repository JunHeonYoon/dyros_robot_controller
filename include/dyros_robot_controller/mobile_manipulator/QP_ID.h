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
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
#include "dyros_robot_controller/qp/QP_base.h"
#include "dyros_robot_controller/mobile_manipulator/robot_data.h"
#include "math_type_define.h"

namespace drc
{
    namespace MobileManipulator
    {
        /**
         * @brief Class for solving inverse dynamics QP problems for mobile manipulators.
         * 
         * This class inherits from QPBase and implements methods to set up and solve
         * inverse dynamics problems for mobile manipulators using Quadratic Programming.
         */
        class QPID : public QP::QPBase
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<MobileManipulator::RobotData>) Shared pointer to the RobotData class.
                 * @param dt (double) Control loop time step in seconds.
                 * @param solver (QP::SolverType) QP backend to use.
                 *               Defaults to QP::SolverType::DAQP; pass
                 *               QP::SolverType::OSQP or QP::SolverType::QPOASES for the others.
                 */
                QPID(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                     QP::SolverType solver = QP::SolverType::DAQP);

                /**
                 * @brief Set task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task space acceleration tracking for all the links in the URDF.
                 */
                void setTrackingWeight(const Vector6d w_tracking);

                /**
                 * @brief Set task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 */
                void setTrackingWeight(const std::map<std::string, Vector6d> link_w_tracking) { link_w_tracking_ = link_w_tracking; }

                /**
                 * @brief Set actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setJointVelWeight(const Eigen::Ref<const VectorXd>& w_vel_damping)
                {
                    if(w_vel_damping.size() != mani_dof_+3) throw std::invalid_argument("QPID: w_vel_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
                    w_vel_damping_ = w_vel_damping;
                }

                /**
                 * @brief Set actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setJointAccWeight(const Eigen::Ref<const VectorXd>& w_acc_damping)
                {
                    if(w_acc_damping.size() != mani_dof_+3) throw std::invalid_argument("QPID: w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
                    w_acc_damping_ = w_acc_damping;
                }
                /**
                 * @brief Set the weight vectors for the cost terms.
                 * @param w_tracking (Vector6d) Weight for task space acceleration tracking for all the links in the URDF.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setWeight(const Vector6d w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping);
                
                /**
                 * @brief Set the weight vectors for the cost terms.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, w].
                 */
                void setWeight(const std::map<std::string, Vector6d> link_w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the desired task space acceleration for each link.
                 * @param link_xddot_desired (std::map<std::string, Vector6d>) Desired task space acceleration (6D twist) per links.
                 */
                void setDesiredTaskAcc(const std::map<std::string, Vector6d> &link_xddot_desired);

                /**
                 * @brief Get the optimal joint acceleration and torque by solving QP.
                 * @param opt_qddot   (Eigen::VectorXd) Optimal joint acceleration.
                 * @param opt_torque   (Eigen::VectorXd) Optimal joint torque; zero for the mobile base.
                 * @param time_status  (TimeDuration) Time durations structure for the QP solving process
                 * @return (bool) True if the problem was solved successfully.
                 */
                bool getOptJoint(Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque, QP::TimeDuration &time_status);

                /**
                 * @brief Get the joint acceleration and torque of a given v_dot instead of the solution of the QP.
                 * @param v_dot      (Eigen::VectorXd) Acceleration of v.
                 * @param opt_qddot   (Eigen::VectorXd) Joint acceleration.
                 * @param opt_torque   (Eigen::VectorXd) Joint torque; zero for the mobile base.
                 */
                void getJoint(const Eigen::Ref<const VectorXd>& v_dot, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque);

                /** @brief Get v = (qdot_mani, base velocity) at the current state. */
                VectorXd getV() const;
                /** @brief Get v_dot of the last call. */
                const VectorXd& getVDot() const { return v_dot_prev_; }
                /** @brief Forget u of the last call: the next call has no input change cost. */
                void reset() { u_prev_.resize(0); }
                /** @brief Get the limits of |v| and |v_dot|. */
                const VectorXd& getVLimit() const { return v_max_; }
                const VectorXd& getVDotLimit() const { return v_dot_max_; }
    
            protected:
                /**
                 * @brief Struct to hold the indices of the QP variables and constraints.
                 */
                struct QPIndex
                {
                    // decision variables: u = (torque_manipulator, base acceleration)
                    int u_start;

                    int u_size;

                    // manipulator and mobile base in u and in v = (qdot_manipulator, base velocity)
                    int mani_start;
                    int base_start;

                    int mani_size;
                    int base_size;
                    
                    // inequality
                    int con_q_mani_min_start;    // min q_manipulator
                    int con_q_mani_max_start;    // max q_manipulator
                    int con_qdot_mani_min_start; // min qdot_manipulator
                    int con_qdot_mani_max_start; // max qdot_manipulator
                    int con_sing_start;          // singularity
                    int con_sel_col_start;       // self collision
                    int con_base_pos_min_start;  // mobile base position min
                    int con_base_pos_max_start;  // mobile base position max
                    int con_base_vel_min_start;  // mobile base velocity min
                    int con_base_vel_max_start;  // mobile base velocity max
                    int con_qddot_mani_start;    // qddot_manipulator limit
    
                    int con_q_mani_min_size;    // min q_manipulator size
                    int con_q_mani_max_size;    // max q_manipulator size
                    int con_qdot_mani_min_size; // min qdot_manipulator size
                    int con_qdot_mani_max_size; // max qdot_manipulator size
                    int con_sing_size;          // singularity size (one per task link)
                    int con_sel_col_size;       // self collision size (at least one per pair of vertices)
                    int con_base_pos_min_size;  // mobile base position min size
                    int con_base_pos_max_size;  // mobile base position max size
                    int con_base_vel_min_size;  // mobile base velocity min size
                    int con_base_vel_max_size;  // mobile base velocity max size
                    int con_qddot_mani_size;    // qddot_manipulator limit size
                }si_index_;
    
                std::shared_ptr<MobileManipulator::RobotData> robot_data_; // Shared pointer to the robot data class.
                double dt_;                                                // control time step size
                int actuator_dof_;                                         // Number of actuators in the mobile manipulator
                int mani_dof_;                                             // Number of joints in the manipulator
                int mobi_dof_;                                             // Number of degrees of freedom in the mobile base
                int v_dof_;                                                // Size of v
                std::vector<int> v_idx_;                                   // v = [qdot_mani; v_x, v_y, w](v_idx_), without v_y for the differential drive
                
                std::map<std::string, Vector6d> link_xddot_desired_; // Desired task acceleration per links
                std::map<std::string, Vector6d> link_w_tracking_; // weight for task acceleration tracking per links; || x_i_ddot_des - J_i_tilda*v_dot - J_i_tilda_dot*v ||
                VectorXd w_vel_damping_;                          // weight for actuator velocity damping;            || v_dot*dt + v ||
                VectorXd w_acc_damping_;                          // weight for actuator acceleration damping;        || v_dot ||

                VectorXd v_max_;         // limits of v
                VectorXd v_dot_max_;     // limits of v_dot

                // model at the current state
                VectorXd v_;             // (qdot_mani, base velocity)
                MatrixXd S_v_;           // qdot_actuated = S_v * v
                VectorXd S_dot_v_;       // qddot = S * S_v * v_dot + S_dot_v
                MatrixXd M_tilda_;       // torque_mani = M_tilda * v_dot + g_tilda
                VectorXd g_tilda_;
                VectorXd f_;             // v_dot = f + g*u
                MatrixXd g_;
                Manipulator::AllPairDistResult dist_data_; // self collision distances of every pair of vertices

                // v_dot and u of the last call
                VectorXd v_dot_prev_;
                VectorXd u_prev_;

                /** @brief Set the indices and the size of the QP for the number of task links. */
                void setQPIndex(const int num_links);
                /** @brief Update the model at the current state. */
                void updateModel();
                /** @brief Update the self collision distances, and the size of the QP if they need more constraints. */
                virtual void updateSelfCollision();
                /** @brief Set the joint acceleration and torque from u. */
                void setOutput(const Eigen::Ref<const VectorXd>& u, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque);

                /**
                 * @brief Set the cost function which minimizes task space acceleration error.
                 *        v = (qdot_mani, base velocity) and u = (tau, base acceleration) with v_dot = f + g*u, u_prev is u of the last call.
                 *
                 *   ```
                 *      min      Σ_i || x_i_ddot_des - J_i_tilda*v_dot - J_i_tilda_dot*v ||_W1_i^2
                 *      [u]        + || v_dot ||_W2^2
                 *                 + || dt*v_dot + v ||_W3^2
                 *                 + 10*|| u - u_prev ||^2
                 *
                 *   =>    min       1/2 * v_dot^T * H * v_dot + h^T * v_dot + 10*|| u - u_prev ||^2
                 *         [u]       H = 2*Σ(J_i_tilda.T*W1_i*J_i_tilda) + 2*W2 + 2*dt^2*W3
                 *                   h = -2*Σ(J_i_tilda.T*W1_i*(x_i_ddot_des - J_i_tilda_dot*v)) + 2*dt*W3*v
                 *
                 *   =>    min       1/2 * u^T * (g.T*H*g + 20*I) * u + (g.T*(H*f + h) - 20*u_prev)^T * u
                 *         [u]
                 *   ```
                 */
                void setCost() override;
                /**
                 * @brief Set the bound constraint which limits the torque command and the base acceleration.
                 *
                 *   ```
                 *   subject to [   -tau_max    ] <= u <= [    tau_max    ]
                 *              [ -base_acc_max ]         [  base_acc_max ]
                 *   ```
                 */
                void setBoundConstraint() override;
                /**
                 * @brief Set the inequality constraints which limit manipulator joint angles and velocities and mobile base position and velocity, avoid singularity and self collision by 1st or 2nd-order CBF.
                 *
                 * Every constraint is on v_dot, lb <= A*v_dot <= ub, and with v_dot = f + g*u
                 *
                 *   ```
                 *   subject to lb - A*f <= A*g*u <= ub - A*f
                 *   ```
                 *
                 * 1st-order CBF condition: hdot(x) >= -a*h(x)
                 * 2nd-order CBF condition: hddot(x) >= -2*a*hdot(x) - a^2*h(x)
                 *
                 *  1. (2nd-order CBF) Manipulator joint angle limit:
                 *     h_p_min(q_mani) = q_mani - q_mani_min >= 0  ->  hdot_p_min = qdot_mani   ->  hddot_p_min = qddot_mani
                 *     h_p_max(q_mani) = q_mani_max - q_mani >= 0  ->  hdot_p_max = -qdot_mani  ->  hddot_p_max = -qddot_mani
                 *
                 *   ```
                 *   => subject to [  I_mani  0 ] * v_dot >= [ -2*a*qdot_mani - a^2*(q_mani - q_mani_min) ]
                 *                 [ -I_mani  0 ]            [  2*a*qdot_mani - a^2*(q_mani_max - q_mani) ]
                 *   ```
                 *
                 *  2. (1st-order CBF) Manipulator joint velocity limit:
                 *     h_v_min(qdot_mani) = qdot_mani - qdot_mani_min >= 0  ->  hdot_v_min = qddot_mani
                 *     h_v_max(qdot_mani) = qdot_mani_max - qdot_mani >= 0  ->  hdot_v_max = -qddot_mani
                 *
                 *   ```
                 *   => subject to [  I_mani  0 ] * v_dot >= [ -a*(qdot_mani - qdot_mani_min) ]
                 *                 [ -I_mani  0 ]            [ -a*(qdot_mani_max - qdot_mani) ]
                 *   ```
                 *
                 *  3. (2nd-order CBF) Singularity avoidance of every task link:
                 *     h_sing(q_mani) = manipulability(q_mani) - eps_sing_min >= 0
                 *     hdot_sing = ∇_(q_mani) manipulability.T * qdot_mani
                 *     hddot_sing = (∇_(q_mani) manipulability.T)dot * qdot_mani + ∇_(q_mani) manipulability.T * qddot_mani
                 *
                 *   ```
                 *   => subject to [ ∇_(q_mani) manipulability.T  0 ] * v_dot >= [ -(∇_(q_mani) manipulability.T)dot*qdot_mani - 2*a*∇_(q_mani) manipulability.T*qdot_mani - a^2*(manipulability - eps_sing_min) ]
                 *   ```
                 *
                 *  4. (2nd-order CBF) Self collision avoidance of every pair of vertices:
                 *     h_selcol(q_mani) = self_dist(q_mani) - eps_selcol_min >= 0
                 *     hdot_selcol = ∇_(q_mani) self_dist^T * qdot_mani
                 *     hddot_selcol = (∇_(q_mani) self_dist.T)dot * qdot_mani + ∇_(q_mani) self_dist.T * qddot_mani
                 *
                 *   ```
                 *   => subject to [ ∇_(q_mani) self_dist.T  0 ] * v_dot >= [ -(∇_(q_mani) self_dist.T)dot*qdot_mani - 2*a*∇_(q_mani) self_dist.T*qdot_mani - a^2*(self_dist - eps_selcol_min) ]
                 *   ```
                 *
                 *  5. (2nd-order CBF) Mobile base position limit: x and y within the limits of the virtual joints of the URDF
                 *  6. (1st-order CBF) Mobile base velocity limit
                 *  7. Manipulator joint acceleration limit: -qddot_mani_max <= qddot_mani <= qddot_mani_max
                 */
                void setIneqConstraint() override;
                /**
                 * @brief No equality constraint: the equations of motion M_tilda * v_dot + g_tilda = tau are in v_dot = f + g*u.
                 */
                void setEqConstraint() override {}
        };
    } // namespace MobileManipulator
} // namespace drc
