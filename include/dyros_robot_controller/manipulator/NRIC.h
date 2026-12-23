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

// NRIC -- the nonlinear robust internal-loop compensator of the arms (Ko & Chung). The controller acts on the
// compensator's nominal state, which is advanced with the dynamics the caller supplies at every step: the arm block of
// the whole-body actuated dynamics, whose bias carries the reaction of the base's motion, so the nominal model
// reproduces the arm acceleration the controller intended. The auxiliary torque drives the robot toward the nominal
// state. RobotController::NRIC runs it after the control input of each control cycle.
#pragma once
#include "dyros_robot_controller/manipulator/robot_data.h"
#include <Eigen/Dense>
#include <memory>

namespace drc
{
    namespace Manipulator
    {
        class NRIC
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW

                /**
                 * @brief Constructor.
                 * @param robot_data    (std::shared_ptr<RobotData>) The arm; its mass matrix sets the gain K_r.
                 * @param dt            (double) Control period [s].
                 * @param kr            (double) Gain of the auxiliary torque, per unit of the arm's inertia.
                 * @param kp            (double) Proportional gain on the position error.
                 * @param ki            (double) Integral gain on the position error.
                 * @param inertia_floor (double) Lower bound on the inertia that scales K_r.
                 * @param reset_error   (double) Position error [rad] beyond which the nominal state is reset to the robot's.
                 */
                NRIC(std::shared_ptr<RobotData> robot_data, double dt, double kr, double kp, double ki,
                     double inertia_floor, double reset_error = 0.05);
                ~NRIC();

                /** @brief Reset the nominal state to the robot's state, and K_r to the inertia there. */
                void reset(const Eigen::Ref<const Eigen::VectorXd>& q, const Eigen::Ref<const Eigen::VectorXd>& qdot);
                bool initialized() const { return initialized_; }
                /** @brief Resets of the nominal state to the robot's, beyond reset_error. */
                long resetCount() const { return resets_; }

                /**
                 * @brief The dynamics the nominal model is advanced with over the next step: qddot_n = mass^{-1} (tau_sat - bias),
                 *        tau_sat the torque clipped to the effort limits. All are for the arm block of the whole body at the nominal
                 *        arm state.
                 */
                void setNominalDynamics(const Eigen::Ref<const Eigen::MatrixXd>& mass, const Eigen::Ref<const Eigen::VectorXd>& bias,
                                        const std::pair<Eigen::VectorXd, Eigen::VectorXd>& torque_limit)
                {
                    mass_ = mass;
                    bias_ = bias;
                    tau_lb_ = torque_limit.first;
                    tau_ub_ = torque_limit.second;
                }

                /**
                 * @brief One step.
                 * @param tau_n        (Eigen::VectorXd) The controller's torque, gravity included.
                 * @param q            (Eigen::VectorXd) The robot's joint positions.
                 * @param qdot         (Eigen::VectorXd) The robot's joint velocities.
                 * @param torque_limit (std::pair<Eigen::VectorXd, Eigen::VectorXd>) The effort limits at the robot's state.
                 * @return (Eigen::VectorXd) The torque to apply, gravity included, clipped to @p torque_limit.
                 */
                Eigen::VectorXd step(const Eigen::Ref<const Eigen::VectorXd>& tau_n, const Eigen::Ref<const Eigen::VectorXd>& q,
                                     const Eigen::Ref<const Eigen::VectorXd>& qdot,
                                     const std::pair<Eigen::VectorXd, Eigen::VectorXd>& torque_limit);

                const Eigen::VectorXd& nominalPosition() const { return q_n_; }
                const Eigen::VectorXd& nominalVelocity() const { return qdot_n_; }

            private:
                std::shared_ptr<RobotData> robot_data_;
                int dof_ = 0;
                double dt_ = 0.0, kr_ = 0.0, kp_ = 0.0, ki_ = 0.0, inertia_floor_ = 0.0;
                bool initialized_ = false;
                Eigen::VectorXd Kr_, q_n_, qdot_n_, integral_, tau_a_, tau_lb_, tau_ub_;
                Eigen::MatrixXd mass_;
                Eigen::VectorXd bias_;
                Eigen::Array<bool, Eigen::Dynamic, 1> clamped_;
                double reset_error_ = 0.0;
                long resets_ = 0;
                // statistics, printed when the compensator is destroyed
                long steps_ = 0, applied_clipped_ = 0;
                double max_abs_error_ = 0.0, max_abs_aux_ = 0.0;
        };
    } // namespace Manipulator
} // namespace drc
