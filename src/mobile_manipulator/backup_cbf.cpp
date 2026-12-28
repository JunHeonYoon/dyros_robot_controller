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
                                       const Eigen::Ref<const VectorXd>& c, const Eigen::Ref<const VectorXd>& v_dot_b)
        {
            A_ = A;
            b_ = b;
            c_ = c;
            v_dot_b_ = v_dot_b;

            // the number of rows changes in steps of 8, as every change of the size allocates the memory of the solver
            s_start_ = si_index_.u_start + si_index_.u_size;
            s_size_ = si_index_.u_size;
            const int nx = s_start_ + s_size_;
            const int nineq = (static_cast<int>(b_.size()) + 7) / 8 * 8 + 2 * s_size_ + si_index_.mani_size;
            if (nx != nx_ || nineq != nineqc_) setQPsize(nx, nx, nineq, 0);
        }

        VectorXd QPBackupCBF::getInput(const Eigen::Ref<const VectorXd>& v_dot)
        {
            updateModel();
            VectorXd u = v_dot; // the base acceleration is the input of the mobile base
            u.segment(si_index_.mani_start, si_index_.mani_size) = M_tilda_ * v_dot + g_tilda_;
            return u;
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

            // -s <= v_dot - v_dot_b <= s with v_dot = f + g*u
            const MatrixXd I = MatrixXd::Identity(s_size_, s_size_);
            A_ineq_ds_.block(0, si_index_.u_start, s_size_, si_index_.u_size) = g_;
            A_ineq_ds_.block(0, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(0, s_size_) = v_dot_b_ - f_;
            A_ineq_ds_.block(s_size_, si_index_.u_start, s_size_, si_index_.u_size) = -g_;
            A_ineq_ds_.block(s_size_, s_start_, s_size_, s_size_) = I;
            l_ineq_ds_.segment(s_size_, s_size_) = f_ - v_dot_b_;

            // -qddot_mani_max <= qddot_mani <= qddot_mani_max
            const int row_qddot = 2 * s_size_, row_con = row_qddot + si_index_.mani_size;
            const VectorXd qddot_mani_max = v_dot_max_.segment(si_index_.mani_start, si_index_.mani_size);
            const VectorXd f_mani = f_.segment(si_index_.mani_start, si_index_.mani_size);
            A_ineq_ds_.block(row_qddot, si_index_.u_start, si_index_.mani_size, si_index_.u_size) = g_.middleRows(si_index_.mani_start, si_index_.mani_size);
            l_ineq_ds_.segment(row_qddot, si_index_.mani_size) = (-qddot_mani_max - f_mani).cwiseMax(-QP::DRC_QP_INFTY);
            u_ineq_ds_.segment(row_qddot, si_index_.mani_size) = (qddot_mani_max - f_mani).cwiseMin(QP::DRC_QP_INFTY);

            // A*v_dot - c*(s_1 + ... + s_n) >= b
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

            // x = (p, v) with p = (q_mani, x, y, theta) and v = (qdot_mani, base velocity): x and y within the limits of the virtual
            // joints of the URDF, no limit of theta
            const VectorXd v_lim = QP_moma_->getVLimit();
            const auto q_lim = moma_robot_data_->getJointPositionLimit();
            const int virtual_start = moma_robot_data_->getJointIndex().virtual_start;
            const VectorXd q_lb = x_lb_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size);
            const VectorXd q_ub = x_ub_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size);
            setStateIndex(3, static_cast<int>(v_lim.size()) - x_index_.mani_size);
            x_lb_.resize(x_index_.x_size);
            x_ub_.resize(x_index_.x_size);
            x_lb_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = q_lb;
            x_ub_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = q_ub;
            x_lb_.segment(x_index_.p_start + x_index_.p_base_start, x_index_.p_base_size) << q_lim.first.segment(virtual_start, 2), -std::numeric_limits<double>::infinity();
            x_ub_.segment(x_index_.p_start + x_index_.p_base_start, x_index_.p_base_size) << q_lim.second.segment(virtual_start, 2), std::numeric_limits<double>::infinity();
            x_lb_.segment(x_index_.v_start, x_index_.v_size) = -v_lim;
            x_ub_.segment(x_index_.v_start, x_index_.v_size) = v_lim;
            v_dot_lim_ = QP_moma_->getVDotLimit();
        }

        void BackupCBF::setParam(const BackupCBFParam& param)
        {
            Manipulator::BackupCBF::setParam(param, {param.joint_position, param.joint_velocity, param.manipulability, param.self_collision,
                                                     param.base_position, param.base_velocity});
        }

        BackupCBFParam BackupCBF::calibrate(const BackupCBFParam& param)
        {
            const std::vector<BackupCBFCoeff> coeff = Manipulator::BackupCBF::calibrate(param, NUM_CON_TYPE);
            BackupCBFParam result = param;
            result.joint_position = coeff[JOINT_POSITION];
            result.joint_velocity = coeff[JOINT_VELOCITY];
            result.manipulability = coeff[MANIPULABILITY];
            result.self_collision = coeff[SELF_COLLISION];
            result.base_position  = coeff[BASE_POSITION];
            result.base_velocity  = coeff[BASE_VELOCITY];
            return result;
        }

        std::shared_ptr<Manipulator::RobotData> BackupCBF::createRobotData() const
        {
            const auto robot_data = createSameRobotData(*moma_robot_data_);
            return std::shared_ptr<Manipulator::RobotData>(robot_data, &robot_data->mani);
        }

        void BackupCBF::reset()
        {
            Manipulator::BackupCBF::reset();
            QP_moma_->reset();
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

            const int pose = x_index_.p_start + x_index_.p_base_start;   // (x, y, theta) in x
            const double theta = x_(pose + 2);
            x_.segment(x_index_.p_start + x_index_.mani_start, x_index_.mani_size) = moma_robot_data_->getManiJointPosition();
            x_.segment(pose, x_index_.p_base_size) = moma_robot_data_->getVirtualJointPosition().head(x_index_.p_base_size);
            x_.segment(x_index_.v_start, x_index_.v_size) = QP_moma_->getV();
            // the yaw is continuous over the control updates
            x_(pose + 2) = theta + std::remainder(x_(pose + 2) - theta, 2.0 * M_PI);
        }

        bool BackupCBF::solveQP(VectorXd& v_dot, Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            const auto A = A_.topRows(num_con_);
            const auto b = b_.head(num_con_);
            const auto c = c_.head(num_con_);
            const VectorXd v_dot_b = backupAcceleration(x_.segment(x_index_.v_start, x_index_.v_size));
            QP::TimeDuration time_status;
            QP_moma_->setCondition(A, b, c, v_dot_b);
            if (!QP_moma_->getOptJoint(opt_qddot, opt_torque, time_status)) return false;
            // the solution is applied only if it satisfies every condition
            const VectorXd solution = QP_moma_->getVDot();
            if (num_con_ > 0 && (A * solution - c * (solution - v_dot_b).lpNorm<1>() - b).minCoeff() < -1e-6) return false;
            v_dot = solution;
            return true;
        }

        void BackupCBF::applyBackupPolicy(Eigen::Ref<VectorXd> opt_qddot, Eigen::Ref<VectorXd> opt_torque)
        {
            QP_moma_->setOutput(backupPolicy(x_), opt_qddot, opt_torque);
        }

        VectorXd BackupCBF::backupPolicy(const VectorXd& x)
        {
            return QP_moma_->getInput(backupAcceleration(x.segment(x_index_.v_start, x_index_.v_size)));
        }

        VectorXd BackupCBF::predictState(const VectorXd& x, const VectorXd& v_dot) const
        {
            // the base pose by the mean base velocity over the time step at the yaw of its middle
            VectorXd x_next = Manipulator::BackupCBF::predictState(x, v_dot);
            const int pose = x_index_.p_start + x_index_.p_base_start;   // (x, y, theta) in x
            const VectorXd base_vel = 0.5 * (x + x_next).segment(x_index_.v_start + x_index_.v_base_start, x_index_.v_base_size);
            const double v_x = base_vel(0), v_y = x_index_.v_base_size == 3 ? base_vel(1) : 0.0, omega = base_vel(x_index_.v_base_size - 1);
            const double theta = x(pose + 2) + 0.5 * dt_ * omega;
            x_next(pose)     += dt_ * (v_x * std::cos(theta) - v_y * std::sin(theta));
            x_next(pose + 1) += dt_ * (v_x * std::sin(theta) + v_y * std::cos(theta));
            x_next(pose + 2) += dt_ * omega;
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
            const int pose = x_index_.p_start + x_index_.p_base_start;            // (x, y, theta) in x
            const int base_vel = x_index_.v_start + x_index_.v_base_start;        // base velocity in x
            const int omega = x_index_.v_base_start + x_index_.v_base_size - 1;   // yaw rate in v
            std::vector<double> times = {0.0, t};
            for (int i = x_index_.v_base_start; i < x_index_.v_base_start + x_index_.v_base_size; ++i)
            {
                const double t_s = computeSaturationTime(i, x(x_index_.v_start + i));
                if (t_s > std::min(0.0, t) && t_s < std::max(0.0, t)) times.push_back(t_s);
            }
            std::sort(times.begin(), times.end());
            Vector2d p = Vector2d::Zero();            // displacement of (x, y)
            MatrixXd dp_dv = MatrixXd::Zero(2, x_index_.v_base_size);   // with respect to the base velocity
            for (std::size_t k = 0; k + 1 < times.size(); ++k)
            {
                const int n = std::max(1, static_cast<int>(std::ceil((times[k + 1] - times[k]) / 0.25)));
                const double half = 0.5 * (times[k + 1] - times[k]) / n;
                for (int l = 0; l < 8 * n; ++l)
                {
                    const double tau = times[k] + half * (2 * (l / 8) + 1 + node[l % 8]);
                    const double d_tau = (t < 0.0 ? -1.0 : 1.0) * half * weight[l % 8];
                    const Vector4d yaw = computeVelocityFlow(omega, x(x_index_.v_start + omega), tau);
                    const double c = std::cos(x(pose + 2) + yaw(0)), s = std::sin(x(pose + 2) + yaw(0));
                    Vector2d p_dot = Vector2d::Zero();
                    for (int i = 0; i < x_index_.v_base_size - 1; ++i)
                    {
                        const Vector4d flow = computeVelocityFlow(x_index_.v_base_start + i, x(base_vel + i), tau);
                        const Vector2d direction = i == 0 ? Vector2d(c, s) : Vector2d(-s, c);
                        p_dot += flow(1) * direction;
                        dp_dv.col(i) += d_tau * flow(3) * direction;
                    }
                    p += d_tau * p_dot;
                    dp_dv.col(x_index_.v_base_size - 1) += d_tau * yaw(2) * Vector2d(-p_dot(1), p_dot(0));
                }
            }
            const Vector4d yaw = computeVelocityFlow(omega, x(x_index_.v_start + omega), t);
            Phi.segment(pose, x_index_.p_base_size) += Vector3d(p(0), p(1), yaw(0));
            Q.block(pose, pose + 2, 2, 1) = Vector2d(-p(1), p(0));
            Q.block(pose, base_vel, 2, x_index_.v_base_size) = dp_dv;
            Q(pose + 2, x_index_.v_start + omega) = yaw(2);
        }
    } // namespace MobileManipulator
} // namespace drc
