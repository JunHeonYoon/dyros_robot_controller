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

#include <sstream>
#include "dyros_robot_controller/manipulator/NRIC.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace drc
{
    namespace Manipulator
    {
        NRIC::NRIC(std::shared_ptr<RobotData> robot_data, double dt, const NRICParam& param)
        : robot_data_(std::move(robot_data)), dt_(dt), kr_(param.kr), kp_(param.kp), ki_(param.ki),
          inertia_floor_(param.inertia_floor), reset_error_(param.reset_error)
        {
            std::ostringstream invalid;
            auto check = [&](const char* name, const double value, const bool positive, const char* meaning)
            {
                if (std::isfinite(value) && (positive ? value > 0.0 : value >= 0.0)) return;
                invalid << "\n  " << name << " = " << value << ": must be " << (positive ? "positive" : "zero or positive") << " (" << meaning << ")";
            };
            check("kr", param.kr, true, "gain of the auxiliary torque, per unit of the arm's inertia");
            check("kp", param.kp, false, "proportional gain on the position error");
            check("ki", param.ki, false, "integral gain on the position error");
            check("inertia_floor", param.inertia_floor, false, "lower bound on the inertia that scales K_r");
            check("reset_error", param.reset_error, false, "position error [rad] beyond which the nominal state is reset, 0: never");
            if (!invalid.str().empty()) throw std::invalid_argument("NRIC: invalid parameters" + invalid.str());

            dof_ = robot_data_->getDof();
            Kr_ = Eigen::VectorXd::Zero(dof_);
            q_n_ = Eigen::VectorXd::Zero(dof_);
            qdot_n_ = Eigen::VectorXd::Zero(dof_);
            integral_ = Eigen::VectorXd::Zero(dof_);
            tau_a_ = Eigen::VectorXd::Zero(dof_);
            clamped_ = Eigen::Array<bool, Eigen::Dynamic, 1>::Constant(dof_, false);
        }

        NRIC::~NRIC()
        {
            if (steps_ > 0)
                std::printf("[NRIC] steps=%ld max|q_n-q|=%.4f rad max|tau_a|=%.2f Nm resets=%ld, a joint's applied torque clipped %ld times\n",
                            steps_, max_abs_error_, max_abs_aux_, resets_, applied_clipped_);
        }

        void NRIC::reset(const Eigen::Ref<const Eigen::VectorXd>& q, const Eigen::Ref<const Eigen::VectorXd>& qdot)
        {
            q_n_ = q;
            qdot_n_ = qdot;
            integral_.setZero();
            tau_a_.setZero();
            clamped_.setConstant(false);
            const Eigen::MatrixXd mass = robot_data_->computeMassMatrix(q);
            for (int i = 0; i < dof_; ++i) Kr_(i) = kr_ * std::max(mass(i, i), inertia_floor_);
            initialized_ = true;
        }

        Eigen::VectorXd NRIC::step(const Eigen::Ref<const Eigen::VectorXd>& tau_n,
                                   const Eigen::Ref<const Eigen::VectorXd>& q,
                                   const Eigen::Ref<const Eigen::VectorXd>& qdot,
                                   const std::pair<Eigen::VectorXd, Eigen::VectorXd>& torque_limit)
        {
            if (!initialized_) reset(q, qdot);
            if (reset_error_ > 0.0 && (q_n_ - q).cwiseAbs().maxCoeff() > reset_error_)
            {
                const Eigen::VectorXd Kr_keep = Kr_;
                reset(q, qdot);
                Kr_ = Kr_keep;
                ++resets_;
            }

            // auxiliary torque from the error to the current nominal state
            const Eigen::VectorXd e = q_n_ - q;
            const Eigen::VectorXd edot = qdot_n_ - qdot;
            for (int i = 0; i < dof_; ++i)
                if (!clamped_(i)) integral_(i) += e(i) * dt_;  // anti-windup
            tau_a_ = Kr_.cwiseProduct(edot + kp_ * e + ki_ * integral_);

            // the nominal model is advanced with the model torque the actuators can apply: a torque beyond the torque limits
            // does not reach the robot, so it does not drive the nominal model either
            if (mass_.rows() != dof_ || mass_.cols() != dof_ || bias_.size() != dof_ || tau_lb_.size() != dof_
                || tau_ub_.size() != dof_ || torque_limit.first.size() != dof_ || torque_limit.second.size() != dof_)
                throw std::logic_error("the compensator's nominal dynamics were not set before its step");
            const Eigen::VectorXd tau_n_sat = tau_n.cwiseMax(tau_lb_).cwiseMin(tau_ub_);
            const Eigen::VectorXd qddot_n = mass_.ldlt().solve(tau_n_sat - bias_);
            qdot_n_ += qddot_n * dt_;
            q_n_ += qdot_n_ * dt_;

            Eigen::VectorXd tau = tau_n_sat + tau_a_;
            for (int i = 0; i < dof_; ++i)
            {
                const double clamped = std::clamp(tau(i), torque_limit.first(i), torque_limit.second(i));
                clamped_(i) = (clamped != tau(i));
                if (clamped_(i)) ++applied_clipped_;
                tau(i) = clamped;
            }
            max_abs_error_ = std::max(max_abs_error_, e.cwiseAbs().maxCoeff());
            max_abs_aux_ = std::max(max_abs_aux_, tau_a_.cwiseAbs().maxCoeff());
            ++steps_;
            return tau;
        }
    } // namespace Manipulator
} // namespace drc
