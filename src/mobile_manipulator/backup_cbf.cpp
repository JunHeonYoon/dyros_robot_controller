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

#include "dyros_robot_controller/mobile_manipulator/backup_cbf.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace drc
{
    namespace MobileManipulator
    {
        namespace
        {
            // robot data of the same robot with its own state
            std::shared_ptr<RobotData> createSameRobotData(const RobotData& robot_data)
            {
                const std::string urdf_source = robot_data.getURDFPath();
                const bool use_xml = urdf_source.find("<robot") != std::string::npos;
                return std::make_shared<RobotData>(robot_data.mobi.getDt(), robot_data.getKineParam(), robot_data.getJointIndex(),
                                                   robot_data.getActuatorIndex(), urdf_source, robot_data.getSRDFPath(),
                                                   robot_data.getPackagePath(), use_xml);
            }
        } // namespace

        // ================================ QP ================================
        void QPBackupCBF::setCondition(const Eigen::Ref<const MatrixXd>& A, const Eigen::Ref<const VectorXd>& b,
                                       const Eigen::Ref<const VectorXd>& c, const Eigen::Ref<const VectorXd>& eta_dot_b)
        {
            A_ = A;
            b_ = b;
            c_ = c;
            eta_dot_b_ = eta_dot_b;

            // the number of rows changes in steps of 8, as every change of the size allocates the memory of the solver
            s_start_ = si_index_.u_start + si_index_.u_size;
            s_size_ = v_dof_;
            const int nx = s_start_ + s_size_;
            const int nineq = (static_cast<int>(b_.size()) + 7) / 8 * 8 + 2 * s_size_ + si_index_.mani_size;
            if (nx != nx_ || nineq != nineqc_) setQPsize(nx, nx, nineq, 0);
        }

        void QPBackupCBF::setCost()
        {
            QPID::setCost();
            P_ds_.block(s_start_, s_start_, s_size_, s_size_) = 1e-4 * MatrixXd::Identity(s_size_, s_size_);
        }

        void QPBackupCBF::setBoundConstraint()
        {
            QPID::setBoundConstraint();
            l_bound_ds_.segment(s_start_, s_size_).setZero();
        }

        void QPBackupCBF::setIneqConstraint()
        {
            A_ineq_ds_.setZero(nineqc_, nx_);
            l_ineq_ds_.setConstant(nineqc_,-QP::DRC_QP_INFTY);
            u_ineq_ds_.setConstant(nineqc_,QP::DRC_QP_INFTY);

            // -s <= eta_dot - eta_dot_b <= s with eta_dot = f + g*u
            const MatrixXd I = MatrixXd::Identity(s_size_, s_size_);
            A_ineq_ds_.block(0, si_index_.u_start, s_size_, si_index_.u_size) = g_;
            A_ineq_ds_.block(0, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(0, s_size_) = eta_dot_b_ - f_;
            A_ineq_ds_.block(s_size_, si_index_.u_start, s_size_, si_index_.u_size) = -g_;
            A_ineq_ds_.block(s_size_, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(s_size_, s_size_) = f_ - eta_dot_b_;

            // -qddot_mani_max <= qddot_mani <= qddot_mani_max
            const int row_qddot = 2 * s_size_, row_con = row_qddot + si_index_.mani_size;
            const VectorXd qddot_mani_max = v_dot_max_.segment(si_index_.mani_start, si_index_.mani_size);
            const VectorXd f_mani = f_.segment(si_index_.mani_start, si_index_.mani_size);
            A_ineq_ds_.block(row_qddot, si_index_.u_start, si_index_.mani_size, si_index_.u_size) = g_.middleRows(si_index_.mani_start, si_index_.mani_size);
            l_ineq_ds_.segment(row_qddot, si_index_.mani_size) = (-qddot_mani_max - f_mani).cwiseMax(-QP::DRC_QP_INFTY);
            u_ineq_ds_.segment(row_qddot, si_index_.mani_size) = (qddot_mani_max - f_mani).cwiseMin(QP::DRC_QP_INFTY);

            // A*eta_dot - c*(s_1 + ... + s_n) >= b
            A_ineq_ds_.block(row_con, si_index_.u_start, b_.size(), si_index_.u_size) = A_ * g_;
            A_ineq_ds_.block(row_con, s_start_, b_.size(), s_size_) = -c_ * RowVectorXd::Ones(s_size_);
            l_ineq_ds_.segment(row_con, b_.size()) = b_ - A_ * f_;
        }

        // ================================ Backup CBF ================================
        BackupCBF::BackupCBF(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt)
        : BackupCBF(robot_data, createSameRobotData(*robot_data), dt)
        {
        }

        BackupCBF::BackupCBF(std::shared_ptr<MobileManipulator::RobotData> robot_data, std::shared_ptr<MobileManipulator::RobotData> thread_robot_data, const double dt)
        : Manipulator::BackupCBF(std::shared_ptr<Manipulator::RobotData>(robot_data, &robot_data->mani),
                                 std::shared_ptr<Manipulator::RobotData>(thread_robot_data, &thread_robot_data->mani), dt),
          moma_robot_data_(robot_data), thread_moma_robot_data_(thread_robot_data)
        {
            QP_moma_ = std::make_unique<QPBackupCBF>(moma_robot_data_, dt, QP::SolverType::DAQP);

            // x = (q_mani, x, y, theta, qdot_mani, nu): x and y within the limits of the virtual joints of the URDF, no limit of theta
            const VectorXd eta_lim = QP_moma_->getVLimit();
            const auto q_lim = moma_robot_data_->getJointPositionLimit();
            const int virtual_start = moma_robot_data_->getJointIndex().virtual_start;
            const VectorXd q_lb = x_lb_.head(mani_dof_), q_ub = x_ub_.head(mani_dof_);
            q_dof_ = mani_dof_ + 3;
            eta_dof_ = static_cast<int>(eta_lim.size());
            x_lb_.resize(q_dof_ + eta_dof_);
            x_ub_.resize(q_dof_ + eta_dof_);
            x_lb_ << q_lb, q_lim.first.segment(virtual_start, 2), -std::numeric_limits<double>::infinity(), -eta_lim;
            x_ub_ << q_ub, q_lim.second.segment(virtual_start, 2), std::numeric_limits<double>::infinity(), eta_lim;
            etadot_lim_ = QP_moma_->getVDotLimit();
        }

        std::shared_ptr<Manipulator::RobotData> BackupCBF::createRobotData() const
        {
            const auto robot_data = createSameRobotData(*moma_robot_data_);
            return std::shared_ptr<Manipulator::RobotData>(robot_data, &robot_data->mani);
        }

        void BackupCBF::updateState()
        {
            // SINGLE_RATE computes the control update in its thread, at the state copied to the robot data of the thread
            if (type_ == BackupCBFType::SINGLE_RATE)
                thread_moma_robot_data_->updateState(moma_robot_data_->getVirtualJointPosition(), moma_robot_data_->getMobileJointPosition(),
                                                     moma_robot_data_->getManiJointPosition(), moma_robot_data_->getVirtualJointVelocity(),
                                                     moma_robot_data_->getMobileJointVelocity(), moma_robot_data_->getManiJointVelocity());
            QP_moma_->setRobotData(type_ == BackupCBFType::SINGLE_RATE ? thread_moma_robot_data_ : moma_robot_data_);
            QP_moma_->setDesiredTaskAcc(link_xddot_desired_);

            const double theta = x_(mani_dof_ + 2);
            x_.head(mani_dof_) = moma_robot_data_->getManiJointPosition();
            x_.segment(mani_dof_, 3) = moma_robot_data_->getVirtualJointPosition().head(3);
            x_.tail(eta_dof_) = QP_moma_->getV();
            // the yaw is continuous over the control updates
            x_(mani_dof_ + 2) = theta + std::remainder(x_(mani_dof_ + 2) - theta, 2.0 * M_PI);
        }

        bool BackupCBF::solveQP(VectorXd& eta_dot, Eigen::Ref<VectorXd> opt_etadot, Eigen::Ref<VectorXd> opt_torque)
        {
            const auto A = A_.topRows(num_con_);
            const auto b = b_.head(num_con_);
            const auto c = c_.head(num_con_);
            const VectorXd eta_dot_b = backupPolicy(x_.tail(eta_dof_));
            QP::TimeDuration time_status;
            QP_moma_->setCondition(A, b, c, eta_dot_b);
            if (!QP_moma_->getOptJoint(opt_etadot, opt_torque, time_status)) return false;
            // the solution is applied only if it satisfies every condition
            const VectorXd solution = QP_moma_->getVDot();
            if (num_con_ > 0 && (A * solution - c * (solution - eta_dot_b).lpNorm<1>() - b).minCoeff() < -1e-6) return false;
            eta_dot = solution;
            return true;
        }

        void BackupCBF::applyBackupPolicy(Eigen::Ref<VectorXd> opt_etadot, Eigen::Ref<VectorXd> opt_torque)
        {
            QP_moma_->getJoint(backupPolicy(x_.tail(eta_dof_)), opt_etadot, opt_torque);
        }

        VectorXd BackupCBF::predictState(const VectorXd& x, const VectorXd& eta_dot) const
        {
            // the base pose by the mean twist over the time step at the yaw of its middle
            VectorXd x_next = Manipulator::BackupCBF::predictState(x, eta_dot);
            const int twist_dof = eta_dof_ - mani_dof_;
            const VectorXd nu = 0.5 * (x + x_next).tail(twist_dof);
            const double v_x = nu(0), v_y = twist_dof == 3 ? nu(1) : 0.0, omega = nu(twist_dof - 1);
            const double theta = x(mani_dof_ + 2) + 0.5 * dt_ * omega;
            x_next(mani_dof_)     += dt_ * (v_x * std::cos(theta) - v_y * std::sin(theta));
            x_next(mani_dof_ + 1) += dt_ * (v_x * std::sin(theta) + v_y * std::cos(theta));
            x_next(mani_dof_ + 2) += dt_ * omega;
            return x_next;
        }

        void BackupCBF::computeBackupFlow(const VectorXd& x, const double t, VectorXd& Phi, MatrixXd& Q) const
        {
            Manipulator::BackupCBF::computeBackupFlow(x, t, Phi, Q);
            // Base pose: theta(t) in closed form, and the integral of (v_x cos - v_y sin, v_x sin + v_y cos)(theta) by the 8-point
            // Gauss-Legendre quadrature over intervals of at most 0.25 s, split where a deceleration leaves its limit.
            static const double node[8] = {-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
                                            0.1834346424956498,  0.5255324099163290,  0.7966664774136267,  0.9602898564975363};
            static const double weight[8] = {0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
                                             0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763};
            const int twist_dof = eta_dof_ - mani_dof_, pose = mani_dof_, nu = q_dof_ + mani_dof_, omega = eta_dof_ - 1;
            std::vector<double> times = {0.0, t};
            for (int i = mani_dof_; i < eta_dof_; ++i)
            {
                const double t_s = computeSaturationTime(i, x(q_dof_ + i));
                if (t_s > std::min(0.0, t) && t_s < std::max(0.0, t)) times.push_back(t_s);
            }
            std::sort(times.begin(), times.end());
            Vector2d p = Vector2d::Zero();            // displacement of (x, y)
            MatrixXd dp_dnu = MatrixXd::Zero(2, twist_dof);
            for (std::size_t k = 0; k + 1 < times.size(); ++k)
            {
                const int n = std::max(1, static_cast<int>(std::ceil((times[k + 1] - times[k]) / 0.25)));
                const double half = 0.5 * (times[k + 1] - times[k]) / n;
                for (int l = 0; l < 8 * n; ++l)
                {
                    const double tau = times[k] + half * (2 * (l / 8) + 1 + node[l % 8]);
                    const double d_tau = (t < 0.0 ? -1.0 : 1.0) * half * weight[l % 8];
                    const Vector4d yaw = computeVelocityFlow(omega, x(q_dof_ + omega), tau);
                    const double c = std::cos(x(pose + 2) + yaw(0)), s = std::sin(x(pose + 2) + yaw(0));
                    Vector2d p_dot = Vector2d::Zero();
                    for (int i = 0; i < twist_dof - 1; ++i)
                    {
                        const Vector4d v = computeVelocityFlow(mani_dof_ + i, x(nu + i), tau);
                        const Vector2d direction = i == 0 ? Vector2d(c, s) : Vector2d(-s, c);
                        p_dot += v(1) * direction;
                        dp_dnu.col(i) += d_tau * v(3) * direction;
                    }
                    p += d_tau * p_dot;
                    dp_dnu.col(twist_dof - 1) += d_tau * yaw(2) * Vector2d(-p_dot(1), p_dot(0));
                }
            }
            const Vector4d yaw = computeVelocityFlow(omega, x(q_dof_ + omega), t);
            Phi.segment(pose, 3) += Vector3d(p(0), p(1), yaw(0));
            Q.block(pose, pose + 2, 2, 1) = Vector2d(-p(1), p(0));
            Q.block(pose, nu, 2, twist_dof) = dp_dnu;
            Q(pose + 2, q_dof_ + omega) = yaw(2);
        }
    } // namespace MobileManipulator
} // namespace drc
