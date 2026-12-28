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
#include <vector>
#include <string>
#include "dyros_robot_controller/mobile_manipulator/robot_data.h"
#include "math_type_define.h"
#include "dyros_robot_controller/mobile/robot_controller.h"
#include "dyros_robot_controller/manipulator/robot_controller.h"
#include "dyros_robot_controller/mobile_manipulator/QP_IK.h"
#include "dyros_robot_controller/mobile_manipulator/QP_ID.h"
#include "dyros_robot_controller/mobile_manipulator/HQP_IK.h"
#include "dyros_robot_controller/mobile_manipulator/HQP_ID.h"
#include "dyros_robot_controller/mobile_manipulator/backup_cbf.h"
#include "dyros_robot_controller/manipulator/NRIC.h"

namespace drc
{
    namespace  MobileManipulator
    {
        /**
         * @brief Controller-side base class for mobile manipulator controller.
         *
         * This class consists of functions that compute control inputs for mobile manipulator and helpers that generate smooth trajectories.
         * Joint space functions compute control inputs of the manipulator to track desired joint positions, velocities, or accelerations.
         * Task space functions compute control inputs of the whole body to track desired position or velocity of a link.
        */
        class RobotController : public Mobile::RobotController
        {
            private:
                /// Arm-only controller instance, backed by RobotData::mani (ManipulatorProxy).
                /// Must be declared first so the `mani` reference member can be initialized.
                std::shared_ptr<Manipulator::RobotController> mani_ctrl_;

            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                // =====================================================================
                // === Sub-object accessors (preferred API) =============================
                // =====================================================================
                /** @brief Whole-body controller (world frame, full DOF). Equivalent to *this. */
                RobotController&              moma;
                /** @brief Arm-only controller (mobile-base frame, manipulator DOF only). */
                Manipulator::RobotController& mani;
                /** @brief Mobile-base controller. */
                Mobile::RobotController&      mobi;
                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<MobileManipulator::RobotData>) Shared pointer to the RobotData class.
                */
                RobotController(std::shared_ptr<MobileManipulator::RobotData> robot_data);

                /**
                 * @brief Select the QP backend used by QPIK, QPID, HQPIK and HQPID.
                 * @param solver (QP::SolverType) QP::SolverType::DAQP (default),
                 *               QP::SolverType::OSQP or QP::SolverType::QPOASES.
                 *
                 * Applies to the whole-body solvers and is forwarded to the arm-only
                 * controller exposed as `mani`, so both stay on the same backend. Only
                 * backends compiled into the library can be selected; requesting one that
                 * is unavailable falls back to another with a warning.
                 */
                virtual void setQPSolver(QP::SolverType solver);

                /**
                 * @brief QP backend currently used by the QP-based controllers.
                 */
                QP::SolverType getQPSolver() const { return qp_solver_; }

                // @deprecated soon — use mani.setJointGain() / mani.setJointKpGain() / mani.setJointKvGain()
                /**
                 * @brief Set joint space PD gains for the manipulator.
                 * @param Kp (Eigen::VectorXd) Proportional gains; its size must same as mani_dof.
                 * @param Kv (Eigen::VectorXd) Derivative gains; its size must same as mani_dof.
                */
                virtual void setManipulatorJointGain(const Eigen::Ref<const VectorXd>& Kp,
                                                     const Eigen::Ref<const VectorXd>& Kv);
                /**
                 * @brief Set joint space P gains for the manipulator.
                 * @param Kp (Eigen::VectorXd) Proportional gains; its size must same as mani_dof.
                */
                virtual void setManipulatorJointKpGain(const Eigen::Ref<const VectorXd>& Kp);
                /**
                 * @brief Set joint space D gains for the manipulator.
                 * @param Kv (Eigen::VectorXd) Derivative gains; its size must same as mani_dof.
                */
                virtual void setManipulatorJointKvGain(const Eigen::Ref<const VectorXd>& Kv);

                // @deprecated soon — use moma.setIKGain() / moma.setIDGain() etc.
                /**
                 * @brief Set IK task-space proportional gains for specified links.
                 * @param link_Kp (std::map<std::string, Vector6d>) Link-name to 6D task gain map.
                 * Invalid link names are ignored with a warning.
                 */
                virtual void setIKGain(const std::map<std::string, Vector6d>& link_Kp);

                /**
                 * @brief Set the same IK task-space proportional gain for all link frames.
                 * @param Kp (Vector6d) 6D task-space proportional gain applied to every link.
                 */
                virtual void setIKGain(const Vector6d& Kp);

                /**
                 * @brief Set ID task-space proportional/derivative gains for specified links.
                 * @param link_Kp (std::map<std::string, Vector6d>) Link-name to 6D proportional gain map.
                 * @param link_Kv (std::map<std::string, Vector6d>) Link-name to 6D derivative gain map.
                 */
                virtual void setIDGain(const std::map<std::string, Vector6d>& link_Kp,
                                       const std::map<std::string, Vector6d>& link_Kv);

                /**
                 * @brief Set the same ID task-space proportional/derivative gains for all link frames.
                 * @param Kp (Vector6d) 6D proportional gain applied to every link.
                 * @param Kv (Vector6d) 6D derivative gain applied to every link.
                 */
                virtual void setIDGain(const Vector6d& Kp,
                                       const Vector6d& Kv);

                /**
                 * @brief Set ID task-space proportional gains for specified links.
                 * @param link_Kp (std::map<std::string, Vector6d>) Link-name to 6D proportional gain map.
                 */
                virtual void setIDKpGain(const std::map<std::string, Vector6d>& link_Kp);

                /**
                 * @brief Set the same ID task-space proportional gain for all link frames.
                 * @param Kp (Vector6d) 6D proportional gain applied to every link.
                 */
                virtual void setIDKpGain(const Vector6d& Kp);

                /**
                 * @brief Set ID task-space derivative gains for specified links.
                 * @param link_Kv (std::map<std::string, Vector6d>) Link-name to 6D derivative gain map.
                 */
                virtual void setIDKvGain(const std::map<std::string, Vector6d>& link_Kv);

                /**
                 * @brief Set the same ID task-space derivative gain for all link frames.
                 * @param Kv (Vector6d) 6D derivative gain applied to every link.
                 */
                virtual void setIDKvGain(const Vector6d& Kv);

                // @deprecated soon — use moma.setQPIKGain() / moma.setQPIDGain() etc.
                /**
                 * @brief Set QPIK task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 */
                void setQPIKTrackingGain(const Vector6d& w_tracking);

                /**
                 * @brief Set QPIK task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 */
                void setQPIKTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking);

                /**
                 * @brief Set QPIK actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set QPIK actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPIK.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIKGain(const Vector6d& w_tracking,
                                 const Eigen::Ref<const VectorXd>& w_vel_damping,
                                 const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPIK.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                 const Eigen::Ref<const VectorXd>& w_vel_damping,
                                 const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set QPID task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 */
                void setQPIDTrackingGain(const Vector6d& w_tracking);

                /**
                 * @brief Set QPID task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 */
                void setQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking);

                /**
                 * @brief Set QPID actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set QPID actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);
               
                /**
                 * @brief Set the weight vector for the cost terms of the QPID.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIDGain(const Vector6d& w_tracking,
                                 const Eigen::Ref<const VectorXd>& w_vel_damping,
                                 const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPID.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                 const Eigen::Ref<const VectorXd>& w_vel_damping,
                                 const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set HQPIK task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 */
                void setHQPIKTrackingGain(const Vector6d& w_tracking);

                /**
                 * @brief Set HQPIK task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 */
                void setHQPIKTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking);

                /**
                 * @brief Set HQPIK actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set HQPIK actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPIK.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIKGain(const Vector6d& w_tracking,
                                  const Eigen::Ref<const VectorXd>& w_vel_damping,
                                  const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPIK.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIKGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                  const Eigen::Ref<const VectorXd>& w_vel_damping,
                                  const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set HQPID task tracking weights only.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 */
                void setHQPIDTrackingGain(const Vector6d& w_tracking);

                /**
                 * @brief Set HQPID task tracking weights only.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 */
                void setHQPIDTrackingGain(const std::map<std::string, Vector6d>& link_w_tracking);

                /**
                 * @brief Set HQPID actuator-space velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set HQPID actuator-space acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPID.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIDGain(const Vector6d& w_tracking,
                                  const Eigen::Ref<const VectorXd>& w_vel_damping,
                                  const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPID.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for actuator velocity damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Weight for actuator acceleration damping; its size must same as mani_dof + 3, [manipulator; v_x, v_y, omega].
                 */
                void setHQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                  const Eigen::Ref<const VectorXd>& w_vel_damping,
                                  const Eigen::Ref<const VectorXd>& w_acc_damping);

                // ================================== Mobile Functions ===================================
                // @deprecated soon — use mobi.computeWheelVel() / mobi.computeIKJacobian() / mobi.VelocityCommand()
                /**
                 * @brief Compute wheel velocities from desired base velocity using inverse kinematics.
                 *
                 * @param base_vel (Eigen::Vector3d) Desired base velocity [vx, vy, wz].
                 * @return (Eigen::VectorXd) Computed wheel velocities [rad/s], size = number of wheels.
                */
                virtual VectorXd computeMobileWheelVel(const Vector3d& base_vel);

                /**
                 * @brief Compute inverse kinematics Jacobian of base mobile (maps base velocity to wheel velocity).
                 *
                 * @return (Eigen::MatrixXd) Jacobian matrix of size [wheel_num x 3].
                */
                virtual MatrixXd computeMobileIKJacobian();

                /**
                 * @brief Generate base velocity command with optional constraints (e.g., saturation).
                 *
                 * @param desired_base_vel (Eigen::Vector3d) Desired base velocity [vx, vy, wz].
                 * @return (Eigen::VectorXd) Wheel velocity command (possibly saturated), size = number of wheels.
                */
                virtual VectorXd MobileVelocityCommand(const Vector3d& desired_base_vel);

                // ================================ Joint space Functions ================================
                // @deprecated soon — use mani.moveJointPositionCubic() / mani.moveJointTorqueCubic() etc.
                /**
                 * @brief Perform cubic interpolation between the initial and desired manipulator joint configurations over the given duration.
                 * @param q_mani_target     (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_mani_target  (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_mani_init       (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_mani_init    (Eigen::VectorXd) Initial manipulator joint velocities at the start of the segment.
                 * @param current_time      (double) Current time.
                 * @param init_time         (double) Start time of the segment.
                 * @param duration          (double) Time duration.
                 * @return (Eigen::VectorXd) Desired manipulator joint positions.
                */ 
                virtual VectorXd moveManipulatorJointPositionCubic(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                   const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                   const Eigen::Ref<const VectorXd>& q_mani_init,
                                                                   const Eigen::Ref<const VectorXd>& qdot_mani_init,
                                                                   const double& current_time,
                                                                   const double& init_time,
                                                                   const double& duration);
                /**
                 * @brief Perform cubic interpolation between the initial and desired manipulator joint configurations over the given duration.
                 * @param q_target      (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_target   (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_init        (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_init     (Eigen::VectorXd) Initial manipulator joint velocities at the start of the segment.
                 * @param current_time  (double) Current time.
                 * @param init_time     (double) Start time of the segment.
                 * @param duration      (double) Time duration
                 * @return (Eigen::VectorXd) Desired manipulator joint velocities.
                 */                                        
                virtual VectorXd moveManipulatorJointVelocityCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                                   const Eigen::Ref<const VectorXd>& qdot_target,
                                                                   const Eigen::Ref<const VectorXd>& q_init,
                                                                   const Eigen::Ref<const VectorXd>& qdot_init,
                                                                   const double& current_time,
                                                                   const double& init_time,
                                                                   const double& duration);
                /**
                 * @brief Computes joint torques to achieve desired manipulator joint accelerations using equations of motion about manipulator.
                 * @param qddot_mani_target (Eigen::VectorXd) Desired joint accelerations.
                 * @param use_mass          (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired manipulator joint torques.
                */                             
                virtual VectorXd moveManipulatorJointTorqueStep(const Eigen::Ref<const VectorXd>& qddot_mani_target, const bool use_mass = true);
                /**
                 * @brief Computes joint torques to achieve desired manipulator joint positions & velocities using PD control law.
                 * @param q_mani_target     (Eigen::VectorXd) Desired manipulator joint positions.
                 * @param qdot_mani_target  (Eigen::VectorXd) Desired manipulator joint velocities.
                 * @param use_mass          (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired manipulator joint torques.
                 */
                virtual VectorXd moveManipulatorJointTorqueStep(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                const bool use_mass = true);

                /**
                 * @brief Perform cubic interpolation between the initial and desired manipulator joint configurations over the given duration, then compute manipulator joint torques to follow the resulting trajectory.
                 * @param q_mani_target     (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_mani_target  (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_mani_init       (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_mani_init    (Eigen::VectorXd) Initial manipulator joint velocities at the start of the segment.
                 * @param current_time      (double) Current time.
                 * @param init_time         (double) Start time of the segment.
                 * @param duration          (double) Time duration.
                 * @param use_mass    (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired manipulator joint torques.
                 */          
                virtual VectorXd moveManipulatorJointTorqueCubic(const Eigen::Ref<const VectorXd>& q_mani_target,
                                                                 const Eigen::Ref<const VectorXd>& qdot_mani_target,
                                                                 const Eigen::Ref<const VectorXd>& q_mani_init,
                                                                 const Eigen::Ref<const VectorXd>& qdot_mani_init,
                                                                 const double& current_time,
                                                                 const double& init_time,
                                                                 const double& duration,
                                                                 const bool use_mass = true);

                // ================================ Task space Functions ================================
                // @deprecated soon — use moma.CLIK() / moma.OSF() / moma.QPIK() / moma.QPID() etc.
                /**
                 * @brief Computes mobile base and manipulator joint velocities to achieve desired velocity of a link using closed-loop inverse kinematics, projecting a single null space velocity input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param null_qdot             (Eigen::VectorXd) Desired null space velocity. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Computes mobile base and manipulator joint velocities to achieve desired velocity of a link using closed-loop inverse kinematics.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator);
                /**
                 * @brief Computes mobile base and manipulator joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link using closed-loop inverse kinematics, projecting a single null space velocity input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param null_qdot             (Eigen::VectorXd) Desired null space velocity. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                      const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Computes mobile base and manipulator joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link using closed-loop inverse kinematics.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute mobile base and manipulator joint velocities using CLIK with a single null space velocity input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param null_qdot             (Eigen::VectorXd) Desired null space velocity. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute mobile base and manipulator joint velocities using CLIK.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired acceleration (xddot_desired) of a link using operational space formulation, projecting a single null space input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_qddot_mobile      (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator(Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param null_torque           (Eigen::VectorXd) Desired null input. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                 Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                 const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired acceleration (xddot_desired) of a link using operational space formulation.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                 Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link using operational space formulation, projecting a single null space input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile      (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator(Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param null_torque           (Eigen::VectorXd) Desired null input. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                     Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                     Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                     const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link using operational space formulation.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                     Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                     Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute mobile base accelerations and manipulator joint torques using OSF with a single null space input.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qddot_mobile      (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator(Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param null_torque           (Eigen::VectorXd) Desired null input. Size may be mani_dof, mobi_dof, or actuator_dof.
                 *                              mani_dof applies to manipulator only, mobi_dof applies to mobile only, actuator_dof uses [mobile; manipulator].
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      const double& duration,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                      const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute mobile base accelerations and manipulator joint torques using OSF.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @return (bool) True if sizes are valid and computation succeeded.
                 */
                virtual bool OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      const double& duration,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator);
                /**
                 * @brief Computes velocities for mobile base and manipulator joints to achieve desired velocity (xdot_desired) of a link by solving inverse kinematics QP.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIK.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  const bool time_verbose=false);

                /**
                 * @brief Computes velocities for mobile base and manipulator joints to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse kinematics QP.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                      std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIKStep.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                      const bool time_verbose=false);

                /**
                 * @brief Perform cubic interpolation then compute velocities for mobile base and manipulator joints using QP.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIKCubic.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       const bool time_verbose=false);

                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired acceleration (xddot_desired) of a link by solving inverse dynamics QP.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */      
                virtual bool QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPID.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  const bool time_verbose=false);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse dynamics QP.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */                  
                virtual bool QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                      std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIDStep.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                      const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute mobile base accelerations and manipulator joint torques using QP to follow the resulting trajectory.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIDCubic.
                 * @param link_task_data        (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       const bool time_verbose=false);

                /**
                 * @brief Reset QPID before a new motion. QPID penalises the change of its input from the last call, and
                 *        the input of the last call belongs to the previous motion; the next call has no such cost.
                 */
                void resetQPID();

                /**
                 * @brief Computes velocities for mobile base and manipulator joints to achieve desired velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIK.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xdot_desired.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const bool time_verbose=false);
                /**
                 * @brief Computes velocities for mobile base and manipulator joints to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIKStep.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                       const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation then compute velocities for mobile base and manipulator joints using hierarchical QP.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIKCubic.
                 * @param task_hierarchy        (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration              (double) Time duration.
                 * @param opt_qdot_mobile       (Eigen::VectorXd) Output optimal mobile wheel velocities.
                 * @param opt_qdot_manipulator  (Eigen::VectorXd) Output optimal manipulator joint velocities.
                 * @param time_verbose          (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                        const bool time_verbose=false);

                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired acceleration (xddot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xddot_desired.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPID.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xddot_desired.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   const bool time_verbose=false);
                /**
                 * @brief Computes mobile base accelerations and manipulator joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIDStep.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation then compute mobile base accelerations and manipulator joint torques using hierarchical QP.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIDCubic.
                 * @param task_hierarchy         (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output optimal mobile base accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output optimal manipulator joint torques.
                 * @param time_verbose           (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                        const bool time_verbose=false);


                // ================================ Backup CBF ================================
                /**
                 * @brief Set the parameters of the backup CBF and build it. A type of constraints whose coefficients are
                 *        not valid is not applied, with a warning; so is the manipulability if task_links is empty.
                 * @param param (BackupCBFParam) N, rho, task_links and the coefficients calibrated by calibrateBackupCBFParam.
                 *                               N < 3, rho <= 0, a task link which is not a link of the robot, or no type of
                 *                               constraints with valid coefficients throws std::invalid_argument and the
                 *                               previous backup CBF stays.
                 */
                void setBackupCBFParam(const BackupCBFParam& param);
                /**
                 * @brief Calibrate the coefficients of the backup CBF on random states, which takes minutes. The calibrated
                 *        parameters are printed and returned; they are not set.
                 * @param param (BackupCBFParam) N, rho and task_links; its coefficients are not used.
                 * @return (BackupCBFParam) param with the calibrated coefficients.
                 */
                BackupCBFParam calibrateBackupCBFParam(const BackupCBFParam& param);
                /**
                 * @brief Set the weights of the backup CBF's QP.
                 * @param w_tracking    (Vector6d) Task tracking weight of every link.
                 * @param w_vel_damping (Eigen::VectorXd) Velocity damping per coordinate [manipulator; v_x, v_y, omega].
                 * @param w_acc_damping (Eigen::VectorXd) Acceleration damping per coordinate [manipulator; v_x, v_y, omega].
                 */
                void setBackupCBFGain(const Vector6d& w_tracking,
                                      const Eigen::Ref<const VectorXd>& w_vel_damping,
                                      const Eigen::Ref<const VectorXd>& w_acc_damping);
                /**
                 * @brief Set the weights of the backup CBF's QP, the tracking weight per link.
                 */
                void setBackupCBFGain(const std::map<std::string, Vector6d>& link_w_tracking,
                                      const Eigen::Ref<const VectorXd>& w_vel_damping,
                                      const Eigen::Ref<const VectorXd>& w_acc_damping);
                /**
                 * @brief Set the CPU and the scheduling of the backup CBF's thread (the rollout loop of MULTI_RATE, the
                 *        control update of SINGLE_RATE).
                 * @param cpu      (int) CPU to which the thread is pinned, not pinned if negative.
                 * @param realtime (bool) If true, SCHED_FIFO with priority 60 is used.
                 */
                void setBackupCBFThread(const int cpu, const bool realtime);
                /**
                 * @brief Filtered mobile base accelerations and manipulator joint torques for the desired task
                 *        accelerations (xddot_desired), by the backup CBF. The time of the update is the tasks'
                 *        current_time. If the backup policy was applied, the outputs are its input and false is
                 *        returned.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired and current_time.
                 * @param type                   (BackupCBFType) MULTI_RATE or SINGLE_RATE; a change of the type discards the rollout data.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output manipulator joint torques, gravity included.
                 * @param time_verbose           (std::string&) Output computation time of the control update.
                 * @return (bool) True if the QP's solution was applied.
                 */
                virtual bool BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const BackupCBFType type,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       std::string& time_verbose);
                virtual bool BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const BackupCBFType type,
                                       Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                       const bool time_verbose=false);
                /**
                 * @brief BackupCBF for the desired pose (x_desired) and velocity (xdot_desired) of a link, through the
                 *        task-space PD of setIDGain, as QPIDStep.
                 */
                virtual bool BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const BackupCBFType type,
                                           Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                           Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                           std::string& time_verbose);
                virtual bool BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const BackupCBFType type,
                                           Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                           Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                           const bool time_verbose=false);
                /**
                 * @brief BackupCBFStep along a cubic between the initial and the desired pose over the duration, as
                 *        QPIDCubic.
                 */
                virtual bool BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                            std::string& time_verbose);
                virtual bool BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                            const bool time_verbose=false);
                /**
                 * @brief The input of the backup policy pi_b, v_dot = Sat(-k_b v), at the current state: what BackupCBF
                 *        applies where no QP solution may be applied, and what the caller applies when QPID fails.
                 * @param opt_qddot_mobile       (Eigen::VectorXd) Output mobile wheel accelerations.
                 * @param opt_torque_manipulator (Eigen::VectorXd) Output manipulator joint torques, gravity included.
                 */
                void backupPolicy(Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator);
                /**
                 * @brief The status of the backup CBF and the record of its last control update.
                 */
                BackupCBFInfo getBackupCBFInfo() const;
                /**
                 * @brief Clear the counters of the backup CBF (after a preparation call whose input is not applied).
                 */
                void resetBackupCBFInfo();
                /**
                 * @brief Reset the backup CBF before a new motion: the next call starts as the first one, with new rollout
                 *        data, the control period of one time step and no input change cost.
                 */
                void resetBackupCBF();

                // ================================ NRIC ================================
                /**
                 * @brief Set up the nonlinear robust internal-loop compensator of the arms (NRIC.h).
                 * @param param (NRICParam) Parameters; an invalid value throws std::invalid_argument and the previous
                 *                          compensator stays.
                 */
                void setNRICParam(const NRICParam& param);
                /**
                 * @brief Reset the compensator's nominal state to the measured state of this control cycle.
                 */
                void resetNRIC();
                /**
                 * @brief One step of the compensator, after the control input of this control cycle. Once it runs,
                 *        the QPID and backup CBF calls of the next cycle act on its nominal arm state, which replaces
                 *        the measured arm state written by updateState (the base keeps its measured state).
                 * @param tau_n        (Eigen::VectorXd) The controller's manipulator torques, gravity included.
                 * @param qddot_mobile (Eigen::VectorXd) The controller's mobile wheel accelerations.
                 * @param tau_out      (Eigen::VectorXd) Output torques to apply, gravity included.
                 */
                void NRIC(const Eigen::Ref<const VectorXd>& tau_n, const Eigen::Ref<const VectorXd>& qddot_mobile,
                          Eigen::Ref<Eigen::VectorXd> tau_out);
                /** @brief The compensator's nominal arm state. */
                const VectorXd& getNRICNominalPosition() const;
                const VectorXd& getNRICNominalVelocity() const;

                int getManipulatorDof() const { return mani_dof_; }
                int getMobileDof() const { return mobi_dof_; }

            protected:
                double dt_;                                                 // Control time step in seconds
                int dof_;                                                   // Total degrees of freedom
                int mani_dof_;                                              // Manipulator DOF
                int mobi_dof_;                                              // Mobile robot DOF
                int actuator_dof_;                                          // Number of actuated joints
                std::shared_ptr<MobileManipulator::RobotData> robot_data_;  // Shared pointer to the robot data.

                // Task-space gains
                std::map<std::string, Vector6d> link_IK_Kp_task_;
                std::map<std::string, Vector6d> link_ID_Kp_task_;
                std::map<std::string, Vector6d> link_ID_Kv_task_;

                // Joint space gains
                VectorXd Kp_mani_joint_;
                VectorXd Kv_mani_joint_;

                // QP solvers
                std::unique_ptr<MobileManipulator::QPIK> QP_moma_IK_;
                std::unique_ptr<MobileManipulator::QPID> QP_moma_ID_;

                // HQP solvers
                std::unique_ptr<MobileManipulator::HQPIK> HQP_moma_IK_;
                std::unique_ptr<MobileManipulator::HQPID> HQP_moma_ID_;

                // QP backend shared by all four solvers above
                QP::SolverType qp_solver_ = QP::SolverType::DAQP;

                // the backup CBF, its QP weights and thread placement
                std::unique_ptr<MobileManipulator::BackupCBF> backup_cbf_;
                std::map<std::string, Vector6d> backup_cbf_w_tracking_;
                VectorXd backup_cbf_w_vel_damping_, backup_cbf_w_acc_damping_;
                int backup_cbf_cpu_ = -1;
                bool backup_cbf_realtime_ = false;

                // the compensator and the measured arm state of this control cycle
                std::unique_ptr<Manipulator::NRIC> nric_;
                bool nric_stepped_ = false;                  // the compensator stepped in the last cycle
                VectorXd control_q_mani_, control_qdot_mani_;  // the arm state this controller acts on
                VectorXd measured_q_mani_, measured_qdot_mani_;
                std::pair<VectorXd,VectorXd> measured_torque_limit_mani_;

                /**
                 * @brief The state of this control cycle: at a new cycle (a state written by updateState), the measured arm
                 *        state is kept and, if the compensator stepped in the previous cycle, replaced by its nominal state.
                 */
                void prepareControlState();
                /** @brief Replace the manipulator state of the robot data at the current state of the mobile base. */
                void updateManipulatorState(const Eigen::Ref<const VectorXd>& q_mani, const Eigen::Ref<const VectorXd>& qdot_mani);

                /**
                 * @brief Internal CLIK overload that receives desired task velocities directly.
                 */
                virtual bool CLIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  const Eigen::Ref<const VectorXd>& null_qdot);

                /**
                 * @brief Internal QPIK overload that stores QP timing information in a string.
                 */
                virtual bool QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  std::string& time_verbose);
                /**
                 * @brief Internal OSF overload that receives desired task accelerations directly.
                 */
                virtual bool OSF(const std::map<std::string, Vector6d>& link_xddot_target,
                                 Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                 const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Internal compatibility overload of QPIK with legacy bool argument.
                 */
                virtual bool QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                  const bool time_verbose=false);

                /**
                 * @brief Internal QPID overload that stores QP timing information in a string.
                 */
                virtual bool QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of QPID with legacy bool argument.
                 */
                virtual bool QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                  const bool time_verbose=false);
                /**
                 * @brief Internal HQPIK overload that stores QP timing information in a string.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of HQPIK with legacy bool argument.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot_manipulator,
                                   const bool time_verbose=false);
                /**
                 * @brief Internal HQPID overload that stores QP timing information in a string.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of HQPID with legacy bool argument.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qddot_mobile,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque_manipulator,
                                   const bool time_verbose=false);
        };
    } // namespace MobileManipulator
} // namespace drc
