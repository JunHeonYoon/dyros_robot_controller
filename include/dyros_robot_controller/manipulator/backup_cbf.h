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
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "dyros_robot_controller/manipulator/QP_ID.h"
#include "dyros_robot_controller/manipulator/robot_data.h"
#include "math_type_define.h"

namespace drc
{
    namespace Manipulator
    {
        /**
         * @brief Type of the backup CBF.
         */
        enum class BackupCBFType
        {
            MULTI_RATE,  // rollout loop and control loop run in parallel (Algorithm 1)
            SINGLE_RATE  // every control update computes its own rollout (Ko & Chung)
        };

        /**
         * @brief Status of the backup CBF and its last control update.
         */
        struct BackupCBFInfo
        {
            long updates = 0;         // number of control updates
            long backup_updates = 0;  // number of control updates which applied the backup policy
            long rollouts = 0;        // number of rollouts computed by the rollout loop
            double C_c = 0.0;         // computation time of the last control update [s]
            double C_r = 0.0;         // computation time of the last rollout [s]
            double T_c = 0.0;         // control period [s]

            bool qp_success = false;  // true: QP solution, false: backup policy
            double t = 0.0;           // time of the control update
            VectorXd x;               // state x(t)
            VectorXd v_dot;           // applied acceleration
            VectorXd torque;          // applied torque (opt_torque of getOptJoint)
            double t_r = 0.0;         // reference time of the active data
            VectorXd x_r;             // reference state of the active data
            int N = 0;                // number of backup time instances of the active data
            double delta_x = 0.0;     // ||delta_x|| = ||x - x_b||
        };

        /**
         * @brief Class for solving the QP of the backup CBF for manipulators.
         *
         * This class inherits from QPID and replaces its inequality constraints by the conditions of the backup CBF,
         * with qddot = f + g*tau:
         *
         *   ```
         *      min      cost of QPID
         *    [tau,s]
         *   subject to  bounds of QPID,   qddot_min <= qddot <= qddot_max
         *               A*qddot - c*(s_1 + ... + s_n) >= b,   -s <= qddot - qddot_b <= s
         *   ```
         */
        class QPBackupCBF : public QPID
        {
            public:
                using QPID::QPID;
                /** @brief Set the conditions A*qddot - c*||qddot - qddot_b||_1 >= b. */
                void setCondition(const Eigen::Ref<const MatrixXd>& A, const Eigen::Ref<const VectorXd>& b,
                                  const Eigen::Ref<const VectorXd>& c, const Eigen::Ref<const VectorXd>& qddot_b);
                /** @brief Set the robot data used by the QP. */
                void setRobotData(std::shared_ptr<Manipulator::RobotData> robot_data) { robot_data_ = robot_data; }
                /** @brief Get the torque under which the joint acceleration is qddot. */
                VectorXd getInput(const Eigen::Ref<const VectorXd>& qddot);
                /** @brief Set the joint acceleration and torque from the torque tau. */
                void setOutput(const Eigen::Ref<const VectorXd>& tau, Eigen::Ref<Eigen::VectorXd> opt_qddot, Eigen::Ref<Eigen::VectorXd> opt_torque);

            protected:
                void updateSelfCollision() override {} // in the conditions of the backup CBF
                void setCost() override;
                void setBoundConstraint() override;
                void setIneqConstraint() override;

                MatrixXd A_;
                VectorXd b_, c_, qddot_b_;
                int s_start_ = 0, s_size_ = 0;
        };

        /**
         * @brief Class for the backup CBF safety filter for manipulators.
         *
         * The state is x = (p, v) with the position p and the velocity v; here p = q_mani and v = qdot_mani. The QP
         * is the one of QPID with the conditions of the backup CBF.
         * MobileManipulator::BackupCBF inherits this class and adds the mobile base.
         */
        class BackupCBF
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                static constexpr double k_b = QP::BACKUP_POLICY_GAIN; // gain of the backup policy, pi_b: v_dot = Sat(-k_b * v)
                static constexpr double kappa = QP::BACKUP_CBF_KAPPA; // class K function, alpha(h) = kappa * h

                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<Manipulator::RobotData>) Shared pointer to the RobotData class.
                 * @param dt (double) Control loop time step in seconds.
                 */
                BackupCBF(std::shared_ptr<Manipulator::RobotData> robot_data, const double dt);
                virtual ~BackupCBF() { stopThread(); }

                /**
                 * @brief Set the weight vectors for the cost terms of the QP.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setWeight(const std::map<std::string, Vector6d>& link_w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping)
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    cv_.wait(lock, [this] { return type_ != BackupCBFType::SINGLE_RATE || !busy_; });   // its thread solves the QP
                    QP_mani_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
                }

                /**
                 * @brief Set the parameters. A type of constraints whose coefficients are not valid is not applied, with a
                 *        warning; so is the manipulability if task_links is empty.
                 * @param param (BackupCBFParam) Parameters. N < 3, rho <= 0, a task link which is not a link of the robot, or
                 *                               no type of constraints with valid coefficients throws std::invalid_argument.
                 */
                void setParam(const BackupCBFParam& param);
                /**
                 * @brief Calibrate the coefficients of the margins on random states (minutes) and print the parameters.
                 *        The parameters of this object are cleared: the returned ones are set with setParam.
                 * @param param (BackupCBFParam) N, rho and task_links; its coefficients are not used.
                 * @return (BackupCBFParam) param with the calibrated coefficients.
                 */
                BackupCBFParam calibrate(const BackupCBFParam& param);
                /**
                 * @brief Set the desired task space acceleration for each link.
                 * @param link_xddot_desired (std::map<std::string, Vector6d>) Desired task space acceleration (6D twist) per links.
                 */
                void setDesiredTaskAcc(const std::map<std::string, Vector6d>& link_xddot_desired) { link_xddot_desired_ = link_xddot_desired; }
                /**
                 * @brief Get the joint acceleration and torque at the current state of the robot data. SINGLE_RATE computes each
                 *        control update in its own thread; its input is held until the next update is completed.
                 * @param type       (BackupCBFType) Type of the backup CBF.
                 * @param t          (double) Current time in seconds.
                 * @param opt_qddot (Eigen::VectorXd) Optimal joint acceleration.
                 * @param opt_torque (Eigen::VectorXd) Optimal joint torque.
                 * @return (bool) True if it is the solution of the QP, false if it is the backup policy.
                 */
                bool getOptJoint(const BackupCBFType type, const double t, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque);
                /**
                 * @brief Set the CPU and the scheduling of the thread of the backup CBF.
                 * @param cpu      (int) CPU to which the thread is pinned, not pinned if negative (Linux only).
                 * @param realtime (bool) If true, SCHED_FIFO with priority 60 is used (Linux only).
                 */
                void setThread(const int cpu, const bool realtime);
                /** @brief Get the status and the last control update. */
                BackupCBFInfo getInfo() const;
                /** @brief Clear the status and the input held by SINGLE_RATE. The rollout data are kept. */
                void resetInfo();
                /**
                 * @brief Reset before a new motion: the next call starts as the first one, with new rollout data, the control
                 *        period of one time step and no input change cost.
                 */
                virtual void reset();

            protected:
                /**
                 * @brief Constructor for MobileManipulator::BackupCBF, which has its own QP.
                 * @param thread_robot_data (std::shared_ptr<Manipulator::RobotData>) RobotData of the same robot for the thread.
                 */
                BackupCBF(std::shared_ptr<Manipulator::RobotData> robot_data, std::shared_ptr<Manipulator::RobotData> thread_robot_data, const double dt);

                /**
                 * @brief Rollout data D computed from the reference state x_r at time t_r.
                 */
                struct RolloutData
                {
                    double t_r = 0.0;
                    VectorXd x_r;
                    int N = 0;               // number of backup time instances, 0 if there are no data
                    VectorXd tau;            // tau_j - t_r
                    std::vector<VectorXd> h; // h[j](i) = h_{i,j}(t_r, x_r)
                    std::vector<MatrixXd> G; // G[j].row(i) = G_{i,j}(t_r, x_r)
                };

                /**
                 * @brief Indices of the state x = (p, v), with the position p and the velocity v.
                 */
                struct StateIndex
                {
                    // position and velocity in x
                    int p_start;
                    int v_start;

                    int p_size;
                    int v_size;
                    int x_size;

                    // manipulator and mobile base in p and in v
                    int mani_start;   // q_manipulator in p, qdot_manipulator in v
                    int p_base_start; // base pose (x, y, theta) in p
                    int v_base_start; // base velocity in v

                    int mani_size;
                    int p_base_size;
                    int v_base_size;
                };

                /**
                 * @brief Types of constraints: the index of their coefficients.
                 */
                enum ConType
                {
                    JOINT_POSITION,
                    JOINT_VELOCITY,
                    MANIPULABILITY,
                    SELF_COLLISION,
                    BASE_POSITION,
                    BASE_VELOCITY,
                    NUM_CON_TYPE
                };

                /**
                 * @brief Set N, rho and task_links of param and the coefficients of each type of constraints.
                 * @param coeff (std::vector<BackupCBFCoeff>) Coefficients in the order of ConType, for the types of the robot.
                 */
                void setParam(const BackupCBFParam& param, const std::vector<BackupCBFCoeff>& coeff);
                /**
                 * @brief Calibrate the coefficients of each type of constraints and print the parameters.
                 * @param num_con_type (int) Number of the types of constraints of the robot.
                 * @return (std::vector<BackupCBFCoeff>) Coefficients in the order of ConType.
                 */
                std::vector<BackupCBFCoeff> calibrate(const BackupCBFParam& param, const int num_con_type);
                /** @brief Compute the largest rate of the manipulator acceleration under a held torque on random states. */
                double computeMaxAccelerationRate() const;
                /** @brief Set the indices of the state for the sizes of the base pose and the base velocity. */
                void setStateIndex(const int p_base_size, const int v_base_size);
                /** @brief Update x_ and the model used by the next control update from the robot data. */
                virtual void updateState();
                /** @brief Create another instance of the robot data. */
                virtual std::shared_ptr<Manipulator::RobotData> createRobotData() const;
                /** @brief Solve the QP with the conditions A_ * v_dot - c_ * ||v_dot - v_dot_b||_1 >= b_. */
                virtual bool solveQP(VectorXd& v_dot, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque);
                /** @brief Compute the joint acceleration and torque of the backup policy. */
                virtual void applyBackupPolicy(Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque);

                /** @brief Acceleration of the backup policy, v_dot_b = Sat(-k_b * v). */
                VectorXd backupAcceleration(const VectorXd& v) const { return (-k_b * v).cwiseMax(-v_dot_lim_).cwiseMin(v_dot_lim_); }
                /**
                 * @brief Backup policy pi_b(x): the input under which the acceleration is v_dot_b.
                 * @param x (Eigen::VectorXd) State of the control update; the dynamics are those of the robot data of the QP.
                 * @return (Eigen::VectorXd) Input u = pi_b(x).
                 */
                virtual VectorXd backupPolicy(const VectorXd& x);
                /**
                 * @brief Compute the state x(t + dt) under the acceleration v_dot held over one time step.
                 */
                virtual VectorXd predictState(const VectorXd& x, const VectorXd& v_dot) const;
                /**
                 * @brief Compute the time at which the deceleration of the i-th velocity leaves its limit along the backup
                 *        flow: negative if the deceleration is already below its limit.
                 */
                double computeSaturationTime(const int i, const double v_i) const;
                /**
                 * @brief Compute the backup flow of the i-th velocity in closed form.
                 * @param i     (int) Index of the velocity.
                 * @param v_i (double) Velocity at time 0.
                 * @param t     (double) Time, negative for the flow backward in time.
                 * @return (Eigen::Vector4d) Displacement and velocity at time t, and their derivatives with respect to v_i.
                 */
                Vector4d computeVelocityFlow(const int i, const double v_i, const double t) const;
                /**
                 * @brief Compute the backup flow and its sensitivity in closed form.
                 * @param x   (Eigen::VectorXd) State at time 0.
                 * @param t   (double) Time, negative for the flow backward in time.
                 * @param Phi (Eigen::VectorXd) Output Phi(t; 0, x).
                 * @param Q   (Eigen::MatrixXd) Output Q(t; 0, x) = dPhi/dx.
                 */
                virtual void computeBackupFlow(const VectorXd& x, const double t, VectorXd& Phi, MatrixXd& Q) const;
                /**
                 * @brief Compute the constraints h_i(x) and their gradients.
                 * @param robot_data (Manipulator::RobotData) Robot data used for the computation.
                 * @param x     (Eigen::VectorXd) State.
                 * @param with_grad (bool) If true, compute the gradients of the manipulability and the distances.
                 * @param h     (Eigen::VectorXd) Output constraints: x - x_lb, x_ub - x, manipulability, self collision distances: with the
                 *                                gradients of every pair of vertices, without them of every link pair.
                 * @param dh_dx (Eigen::MatrixXd) Output gradients.
                 */
                void computeConstraint(Manipulator::RobotData& robot_data, const VectorXd& x, const bool with_grad, VectorXd& h, MatrixXd& dh_dx) const;
                /**
                 * @brief Compute the distance bound s_R over [0, T] for the initial speeds |v| <= sigma, at 129 uniform times.
                 */
                VectorXd computeDistanceBound(const VectorXd& sigma) const;
                /** @brief Compute the backup time set {tau_j - t_r} of the reference state x_r. */
                VectorXd computeBackupTimeSet(const VectorXd& x_r) const;
                /** @brief Compute the rollout data D from the reference state x_r on the backup time set tau. */
                void computeRolloutData(Manipulator::RobotData& robot_data, const VectorXd& x_r, const VectorXd& tau, RolloutData& D) const;
                /**
                 * @brief Compute the conditions imposed on the QP (A_, b_, c_) at time t and state x_ from the rollout data D.
                 * @return (bool) False if D cannot be used: t >= tau_N, or Phi(t_r; t, x) is not in R(x_r).
                 */
                bool computeConditions(const RolloutData& D, const double t);
                /** @brief Control update of Algorithm 1 at time t and state x_. */
                bool controlUpdate(const double t, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque);

                /** @brief Set the type and its margins, which discards the rollout data. */
                void setType(const BackupCBFType type);
                /** @brief Thread of the backup CBF: the rollout loop of MULTI_RATE, or the control updates of SINGLE_RATE. */
                void runThread();
                void stopThread();

                std::shared_ptr<Manipulator::RobotData> robot_data_;        // robot data updated by the user
                std::shared_ptr<Manipulator::RobotData> thread_robot_data_; // robot data of the thread
                std::unique_ptr<QPBackupCBF> QP_mani_;                      // QP with the conditions of the backup CBF
                double dt_;                                                 // control time step size
                StateIndex x_index_;                                        // indices of the state x = (p, v)
                VectorXd x_lb_, x_ub_;                                      // limits of the state
                VectorXd con_lb_, con_ub_;                                  // x_lb_ and x_ub_, infinite for a type of constraints which is not applied
                VectorXd v_dot_lim_;                                        // limits of the acceleration

                BackupCBFParam param_;                      // N, rho and the task links of the applied manipulability constraint
                VectorXd c_disc_, c_reuse_1_, c_reuse_2_, L_w_; // coefficients of each type of constraints (ConType)
                bool self_collision_ = true;                // the self collision constraint is applied
                double v_ddot_max_ = 0.0;                   // largest rate of the manipulator acceleration under a held torque
                BackupCBFType type_ = BackupCBFType::MULTI_RATE;
                double T_ = 0.0;                            // backup horizon
                double T_c_ = 0.0;                          // control period, measured in SINGLE_RATE
                double Delta_s_max_ = 0.0;                  // largest distance between two backup time instances
                VectorXi con_type_;                         // constraint i before the self collision -> ConType
                int getConType(const int i) const { return i < con_type_.size() ? con_type_(i) : static_cast<int>(SELF_COLLISION); }
                VectorXd eps_disc_;                         // discretization margins, one value for each type of constraints

                std::map<std::string, Vector6d> link_xddot_desired_; // desired task acceleration per links
                VectorXd x_;                                         // state of the control update
                RolloutData active_, candidate_;                     // active data D_a and candidate data D_c
                VectorXd delta_x_;                                   // delta_x = x - x_b
                bool qp_feasible_ = true;                            // the QP of the previous update was feasible
                int num_con_ = 0;                                    // number of conditions imposed on the QP
                MatrixXd A_;                                         // A_ * v_dot - c_ * ||v_dot - v_dot_b||_1 >= b_
                VectorXd b_, c_;
                double h_min_ = 0.0;                                 // smallest h - eps_disc - c_reuse_2 * ||delta_x||^2

                std::thread thread_;
                int cpu_ = -1;
                bool realtime_ = false;
                mutable std::mutex mutex_;
                std::condition_variable cv_;
                bool busy_ = false, stop_ = false;                   // the thread is computing, the thread has to stop
                double t_ = 0.0;                                     // SINGLE_RATE: time of the last control update
                VectorXd opt_qddot_, opt_torque_;                    // SINGLE_RATE: input held until the next control update
                bool qp_success_ = false;
                BackupCBFInfo info_;
        };
    } // namespace Manipulator
} // namespace drc
