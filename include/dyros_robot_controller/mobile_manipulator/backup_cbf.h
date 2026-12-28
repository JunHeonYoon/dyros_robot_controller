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
#include "dyros_robot_controller/manipulator/backup_cbf.h"
#include "dyros_robot_controller/mobile_manipulator/QP_ID.h"
#include "dyros_robot_controller/mobile_manipulator/robot_data.h"

namespace drc
{
    namespace MobileManipulator
    {
        using Manipulator::BackupCBFInfo;
        using Manipulator::BackupCBFType;

        /**
         * @brief Class for solving the QP of the backup CBF for mobile manipulators.
         *
         * This class inherits from QPID and replaces its inequality constraints by the conditions of the backup CBF,
         * with v_dot = f + g*u:
         *
         *   ```
         *      min      cost of QPID
         *     [u,s]
         *   subject to  bounds of QPID,   -qddot_mani_max <= qddot_mani <= qddot_mani_max
         *               A*v_dot - c*(s_1 + ... + s_n) >= b,   -s <= v_dot - v_dot_b <= s
         *   ```
         */
        class QPBackupCBF : public QPID
        {
            public:
                using QPID::QPID;
                /** @brief Set the conditions A*v_dot - c*||v_dot - v_dot_b||_1 >= b. */
                void setCondition(const Eigen::Ref<const MatrixXd>& A, const Eigen::Ref<const VectorXd>& b,
                                  const Eigen::Ref<const VectorXd>& c, const Eigen::Ref<const VectorXd>& v_dot_b);
                /** @brief Set the robot data used by the QP. */
                void setRobotData(std::shared_ptr<MobileManipulator::RobotData> robot_data) { robot_data_ = robot_data; }
                /** @brief Get the input u under which the acceleration is v_dot. */
                VectorXd getInput(const Eigen::Ref<const VectorXd>& v_dot);
                using QPID::setOutput;

            protected:
                void updateSelfCollision() override {} // in the conditions of the backup CBF
                void setCost() override;
                void setBoundConstraint() override;
                void setIneqConstraint() override;

                MatrixXd A_;
                VectorXd b_, c_, v_dot_b_;
                int s_start_ = 0, s_size_ = 0;
        };

        /**
         * @brief Class for the backup CBF safety filter for mobile manipulators.
         *
         * This class inherits from Manipulator::BackupCBF and adds the mobile base to the state, p = (q_mani, base pose) with
         * the base pose (x, y, theta) and v = (qdot_mani, base velocity) with the base velocity (v_x[, v_y], omega). The QP is
         * the one of QPID with the conditions of the backup CBF.
         */
        class BackupCBF : public Manipulator::BackupCBF
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<MobileManipulator::RobotData>) Shared pointer to the RobotData class.
                 * @param dt (double) Control loop time step in seconds.
                 */
                BackupCBF(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt);
                ~BackupCBF() override { stopThread(); }

                /**
                 * @brief Set the weight vectors for the cost terms of the QP.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task space acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for velocity damping; its size must same as mani_dof + 3.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for acceleration damping; its size must same as mani_dof + 3.
                 */
                void setWeight(const std::map<std::string, Vector6d>& link_w_tracking,
                               const Eigen::Ref<const VectorXd>& w_vel_damping,
                               const Eigen::Ref<const VectorXd>& w_acc_damping)
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    cv_.wait(lock, [this] { return type_ != BackupCBFType::SINGLE_RATE || !busy_; });   // its thread solves the QP
                    QP_moma_->setWeight(link_w_tracking, w_vel_damping, w_acc_damping);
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
                void reset() override;

            protected:
                BackupCBF(std::shared_ptr<MobileManipulator::RobotData> robot_data, std::shared_ptr<MobileManipulator::RobotData> thread_robot_data, const double dt);

                void updateState() override;
                std::shared_ptr<Manipulator::RobotData> createRobotData() const override;
                bool solveQP(VectorXd& v_dot, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque) override;
                void applyBackupPolicy(Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque) override;
                VectorXd backupPolicy(const VectorXd& x) override;
                VectorXd predictState(const VectorXd& x, const VectorXd& v_dot) const override;
                void computeBackupFlow(const VectorXd& x, const double t, VectorXd& Phi, MatrixXd& Q) const override;

                std::shared_ptr<MobileManipulator::RobotData> moma_robot_data_;        // robot data updated by the user
                std::shared_ptr<MobileManipulator::RobotData> thread_moma_robot_data_; // robot data of the thread
                std::unique_ptr<QPBackupCBF> QP_moma_;                                 // QP with the conditions of the backup CBF, in place of QP_mani_
        };
    } // namespace MobileManipulator
} // namespace drc
