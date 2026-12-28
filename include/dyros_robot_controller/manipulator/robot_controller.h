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
#include <memory>
#include <map>
#include <string>
#include <vector>
#include "dyros_robot_controller/manipulator/robot_data.h"
#include "dyros_robot_controller/manipulator/QP_IK.h"
#include "dyros_robot_controller/manipulator/QP_ID.h"
#include "dyros_robot_controller/manipulator/HQP_IK.h"
#include "dyros_robot_controller/manipulator/HQP_ID.h"
#include "dyros_robot_controller/manipulator/backup_cbf.h"
#include "dyros_robot_controller/manipulator/NRIC.h"

namespace drc
{
    /**
     * @brief Controller-side base class for single manipulator controller.
     * 
     * This class consists of functions that compute manipulator control inputs and helpers that generate smooth trajectories.
     * Joint space functions compute control inputs to track desired joint positions, velocities, or accelerations.
     * Task space functions compute control inputs to track desired position, velocity, or acceleration of a link.
     */
    namespace Manipulator
    {
        class RobotController
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                /**
                 * @brief Constructor.
                 * @param robot_data (std::shared_ptr<Manipulator::RobotData>) Shared pointer to the RobotData class.
                 */
                RobotController(std::shared_ptr<Manipulator::RobotData> robot_data);

                /**
                 * @brief Select the QP backend used by QPIK, QPID, HQPIK and HQPID.
                 * @param solver (QP::SolverType) QP::SolverType::DAQP (default),
                 *               QP::SolverType::OSQP or QP::SolverType::QPOASES.
                 *
                 * Only backends compiled into the library can be selected; requesting one
                 * that is unavailable falls back to another with a warning. Takes effect
                 * on the next solve — no controller state is lost.
                 */
                virtual void setQPSolver(QP::SolverType solver);

                /**
                 * @brief QP backend currently used by the QP-based controllers.
                 */
                QP::SolverType getQPSolver() const { return qp_solver_; }

                /**
                 * @brief Set joint space PD gains for the manipulator.
                 * @param Kp (Eigen::VectorXd) Proportional gains; its size must same as dof.
                 * @param Kv (Eigen::VectorXd) Derivative gains; its size must same as dof.
                 */                
                virtual void setJointGain(const Eigen::Ref<const VectorXd>& Kp, 
                                          const Eigen::Ref<const VectorXd>& Kv);
                /**
                 * @brief Set joint space P gains for the manipulator.
                 * @param Kp (Eigen::VectorXd) Proportional gains; its size must same as dof.
                 */                            
                virtual void setJointKpGain(const Eigen::Ref<const VectorXd>& Kp);
                /**
                 * @brief Set joint space D gains for the manipulator.
                 * @param Kv (Eigen::VectorXd) Derivative gains; its size must same as dof.
                 */ 
                virtual void setJointKvGain(const Eigen::Ref<const VectorXd>& Kv);     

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
                 * @brief Set QPIK joint velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 */
                void setQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set QPIK joint acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPIK.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setQPIKGain(const Vector6d& w_tracking,
                                 const Eigen::Ref<const VectorXd>& w_vel_damping,
                                 const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPIK.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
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
                 * @brief Set QPID joint velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 */

                void setQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);
                /**
                 * @brief Set QPID joint acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */

                void setQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPID.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setQPIDGain(const Vector6d& w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the QPID.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping);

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
                 * @brief Set HQPIK joint velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 */
                void setHQPIKJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set HQPIK joint acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setHQPIKJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPIK.
                 * @param w_tracking (Vector6d) Weight for task velocity tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setHQPIKGain(const Vector6d& w_tracking,
                                  const Eigen::Ref<const VectorXd>& w_vel_damping,
                                  const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPIK.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task velocity tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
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
                 * @brief Set HQPID joint velocity damping weights only.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 */
                void setHQPIDJointVelGain(const Eigen::Ref<const VectorXd>& w_vel_damping);

                /**
                 * @brief Set HQPID joint acceleration damping weights only.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setHQPIDJointAccGain(const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPID.
                 * @param w_tracking (Vector6d) Weight for task acceleration tracking for every link.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setHQPIDGain(const Vector6d& w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping);

                /**
                 * @brief Set the weight vector for the cost terms of the HQPID.
                 * @param link_w_tracking (std::map<std::string, Vector6d>) Weight for task acceleration tracking per links.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
                 */
                void setHQPIDGain(const std::map<std::string, Vector6d>& link_w_tracking, const Eigen::Ref<const VectorXd>& w_vel_damping, const Eigen::Ref<const VectorXd>& w_acc_damping);

                // ================================ Joint space Functions ================================
                /**
                 * @brief Perform cubic interpolation between the initial and desired joint configurations over the given duration.
                 * @param q_target      (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_target   (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_init        (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_init     (Eigen::VectorXd) Initial manipulator joint velocities at the start of the segment.
                 * @param current_time  (double) Current time.
                 * @param init_time     (double) Start time of the segment.
                 * @param duration      (double) Time duration
                 * @return (Eigen::VectorXd) Desired joint positions.
                 */
                virtual VectorXd moveJointPositionCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                        const Eigen::Ref<const VectorXd>& qdot_target,
                                                        const Eigen::Ref<const VectorXd>& q_init,
                                                        const Eigen::Ref<const VectorXd>& qdot_init,
                                                        const double& current_time,
                                                        const double& init_time,
                                                        const double& duration);
                /**
                 * @brief Perform cubic interpolation between the initial and desired joint configurations over the given duration.
                 * @param q_target      (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_target   (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_init        (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_init     (Eigen::VectorXd) Initial manipulator joint velocities at the start of the segment.
                 * @param current_time  (double) Current time.
                 * @param init_time     (double) Start time of the segment.
                 * @param duration      (double) Time duration
                 * @return (Eigen::VectorXd) Desired joint velocities.
                 */                                        
                virtual VectorXd moveJointVelocityCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                        const Eigen::Ref<const VectorXd>& qdot_target,
                                                        const Eigen::Ref<const VectorXd>& q_init,
                                                        const Eigen::Ref<const VectorXd>& qdot_init,
                                                        const double& current_time,
                                                        const double& init_time,
                                                        const double& duration);
                /**
                 * @brief Computes joint torques to achieve desired joint accelerations using dynamics.
                 * @param qddot_target (Eigen::VectorXd) Desired manipulator joint accelerations.
                 * @param use_mass     (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired joint torques.
                 */
                virtual VectorXd moveJointTorqueStep(const Eigen::Ref<const VectorXd>& qddot_target, const bool use_mass = true);
                /**
                 * @brief Computes joint torques to achieve desired joint positions & velocities using PD control law.
                 * @param q_target    (Eigen::VectorXd) Desired manipulator joint positions.
                 * @param qdot_target (Eigen::VectorXd) Desired manipulator joint velocities.
                 * @param use_mass    (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired joint torques.
                 */
                virtual VectorXd moveJointTorqueStep(const Eigen::Ref<const VectorXd>& q_target,
                                                     const Eigen::Ref<const VectorXd>& qdot_target,
                                                     const bool use_mass = true);
                /**
                 * @brief Perform cubic interpolation between the initial and desired joint configurations over the given duration, then compute joint torques to follow the resulting trajectory.
                 * @param q_target      (Eigen::VectorXd) Desired manipulator joint positions at the end of the segment.
                 * @param qdot_target   (Eigen::VectorXd) Desired manipulator joint velocities at the end of the segment.
                 * @param q_init        (Eigen::VectorXd) Initial manipulator joint positions at the start of the segment.
                 * @param qdot_init     (Eigen::VectorXd) Initial manipulator joint velocites at the start of the segment.
                 * @param current_time  (double) Current time.
                 * @param init_time     (double) Start time of the segment.
                 * @param duration      (double) Time duration
                 * @param use_mass      (bool) Whether use mass matrix.
                 * @return (Eigen::VectorXd) Desired joint torques.
                 */                          
                virtual VectorXd moveJointTorqueCubic(const Eigen::Ref<const VectorXd>& q_target,
                                                      const Eigen::Ref<const VectorXd>& qdot_target,
                                                      const Eigen::Ref<const VectorXd>& q_init,
                                                      const Eigen::Ref<const VectorXd>& qdot_init,
                                                      const double& current_time,
                                                      const double& init_time,
                                                      const double& duration,
                                                      const bool use_mass = true);
                                                
                // ================================ Task space Functions ================================
                /**
                 * @brief Computes joint velocities to achieve desired velocity of a link by using closed-loop inverse kinematics, projecting null_qdot into null space to exploit redundancy.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @param null_qdot      (Eigen::VectorXd) Desired joint velocity to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Computes joint velocities to achieve desired velocity of a link by using closed-loop inverse kinematics.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @return (bool) True if success.
                 */
                virtual bool CLIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot);
                /**
                 * @brief Computes joint velocity to achieve desired position (x_desired) & velocity (xdot_desired) of a link using closed-loop inverse kinematics, projecting null_qdot into null space to exploit redundancy.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @param null_qdot      (Eigen::VectorXd) Desired joint velocity to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                      const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Computes joint velocity to achieve desired position (x_desired) & velocity (xdot_desired) of a link using closed-loop inverse kinematics.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @return (bool) True if success.
                 */
                virtual bool CLIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration, then compute joint velocities with null_qdot to follow the resulting trajectory.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration       (double) Time duration
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @param null_qdot      (Eigen::VectorXd) Desired joint velocity to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration       (double) Time duration
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @return (bool) True if success.
                 */
                virtual bool CLIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot);
                /**
                 * @brief Computes joint torque to achieve desired acceleration (xddot_desired) of a link using operational space control, projecting null_torque into null space to exploit redundancy.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @param null_torque    (Eigen::VectorXd) Desired joint torque to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque,
                                 const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Computes joint torque to achieve desired acceleration (xddot_desired) of a link using operational space control.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @return (bool) True if success.
                 */
                virtual bool OSF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque);
                /**
                 * @brief Computes joint torque to achieve desired position (x_desired) & velocity (xdot_desired) of a link using operational space control, projecting null_torque into null space to exploit redundancy.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Desired position of a link; it must include (x_desired, xdot_desired).
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @param null_torque    (Eigen::VectorXd) Desired joint torque to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                     Eigen::Ref<Eigen::VectorXd> opt_torque,
                                     const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Computes joint torque to achieve desired position (x_desired) & velocity (xdot_desired) of a link using operational space control.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Desired position of a link; it must include (x_desired, xdot_desired).
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @return (bool) True if success.
                 */
                virtual bool OSFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                     Eigen::Ref<Eigen::VectorXd> opt_torque);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration, then compute joint torques with null_torque to follow the resulting trajectory.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration       (double) Time duration
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @param null_torque    (Eigen::VectorXd) Desired joint torque to be projected on null space.
                 * @return (bool) True if success.
                 */
                virtual bool OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      const double& duration,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque,
                                      const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) and velocity (xdot_desired) over the given duration.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration       (double) Time duration
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @return (bool) True if success.
                 */
                virtual bool OSFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      const double& duration,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque);
                /**
                 * @brief Computes joint velocities to achieve desired velocity (xdot_desired) of a link by solving inverse kinematics QP.
                 * @param link_task_data  (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot       (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                 */
                virtual bool QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIK.
                 * @param link_task_data  (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xdot_desired.
                 * @param opt_qdot    (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                 */
                virtual bool QPIK(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  const bool time_verbose=false);
                /**
                 * @brief Computes joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse kinematics QP.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                      std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIKStep.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_qdot    (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                      const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation then compute joint velocities using QP.
                 * @param link_task_data       (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration             (double) Time duration.
                 * @param opt_qdot             (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIKCubic.
                 * @param link_task_data       (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration             (double) Time duration
                 * @param opt_qdot    (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIKCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       const bool time_verbose=false);
                /**
                 * @brief Computes joint torques to achieve desired acceleration (xddot_desired) of a link by solving inverse dynamics QP.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */                            
                virtual bool QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPID.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPID(const std::map<std::string, TaskSpaceData>& link_task_data,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  const bool time_verbose=false);
                /**
                 * @brief Computes joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link by solving inverse dynamics QP.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */                        
                virtual bool QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque,
                                      std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIDStep.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_desired, xdot_desired).
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIDStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                      Eigen::Ref<Eigen::VectorXd> opt_torque,
                                      const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation between the initial (x_init, xdot_init) and desired link pose (x_desired) & velocity (xdot_desired) over the given duration, then compute joint torques using QP to follow the resulting trajectory.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if the problem was solved successfully.
                */                             
                virtual bool QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of QPIDCubic.
                 * @param link_task_data         (std::map<std::string, TaskSpaceData>) Task space data per links; it must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration               (double) Time duration
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if the problem was solved successfully.
                */
                virtual bool QPIDCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const double& duration,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       const bool time_verbose=false);

                /**
                 * @brief Reset QPID before a new motion. QPID penalises the change of its input from the last call, and
                 *        the input of the last call belongs to the previous motion; the next call has no such cost.
                 */
                void resetQPID();

                /**
                 * @brief Computes joint velocities to achieve desired velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xdot_desired.
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIK.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xdot_desired.
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const bool time_verbose=false);
                /**
                 * @brief Computes joint velocities to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse kinematics QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIKStep.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                       const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation then compute joint velocities using hierarchical QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration      (double) Time duration.
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIKCubic.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration      (double) Time duration.
                 * @param opt_qdot      (Eigen::VectorXd) Output desired joint velocities.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIKCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                        const bool time_verbose=false);

                /**
                 * @brief Computes joint torques to achieve desired acceleration (xddot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xddot_desired.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPID.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include xddot_desired.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   const bool time_verbose=false);
                /**
                 * @brief Computes joint torques to achieve desired position (x_desired) & velocity (xdot_desired) of a link hierarchy by solving hierarchical inverse dynamics QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIDStep.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_desired, xdot_desired).
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDStep(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       const bool time_verbose=false);
                /**
                 * @brief Perform cubic interpolation then compute joint torques using hierarchical QP.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration      (double) Time duration.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (std::string&) Output formatted computation time information for QP.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
                                        std::string& time_verbose);
                /**
                 * @brief Compatibility overload of HQPIDCubic.
                 * @param task_hierarchy (std::vector<std::map<std::string, TaskSpaceData>>) Priority-ordered task hierarchy; each level must include (x_init, xdot_init, x_desired, xdot_desired, control_start_time, current_time).
                 * @param duration      (double) Time duration.
                 * @param opt_torque    (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose  (bool) If true, print the formatted computation time information to std::cout.
                 * @return (bool) True if all levels were solved successfully.
                 */
                virtual bool HQPIDCubic(const std::vector<std::map<std::string, TaskSpaceData>>& task_hierarchy,
                                        const double& duration,
                                        Eigen::Ref<Eigen::VectorXd> opt_torque,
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
                 * @param w_tracking    (Vector6d) Weight for task space acceleration tracking for all the links in the URDF.
                 * @param w_vel_damping (Eigen::VectorXd) Weight for joint velocity damping; its size must same as dof.
                 * @param w_acc_damping (Eigen::VectorXd) Weight for joint acceleration damping; its size must same as dof.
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
                 * @brief Filtered joint torques for the desired task accelerations (xddot_desired), by the backup CBF.
                 *        The time of the update is the tasks' current_time. If the backup policy was applied, the
                 *        output is its torque and false is returned.
                 * @param link_task_data (std::map<std::string, TaskSpaceData>) Task space data per links; it must include xddot_desired and current_time.
                 * @param type           (BackupCBFType) MULTI_RATE or SINGLE_RATE; a change of the type discards the rollout data.
                 * @param opt_torque     (Eigen::VectorXd) Output desired joint torques.
                 * @param time_verbose   (std::string&) Output computation time of the control update.
                 * @return (bool) True if the QP's solution was applied.
                 */
                virtual bool BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const BackupCBFType type,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       std::string& time_verbose);
                virtual bool BackupCBF(const std::map<std::string, TaskSpaceData>& link_task_data,
                                       const BackupCBFType type,
                                       Eigen::Ref<Eigen::VectorXd> opt_torque,
                                       const bool time_verbose=false);
                /**
                 * @brief BackupCBF for the desired pose (x_desired) and velocity (xdot_desired) of a link, through the
                 *        task-space PD of setIDGain, as QPIDStep.
                 */
                virtual bool BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const BackupCBFType type,
                                           Eigen::Ref<Eigen::VectorXd> opt_torque,
                                           std::string& time_verbose);
                virtual bool BackupCBFStep(const std::map<std::string, TaskSpaceData>& link_task_data,
                                           const BackupCBFType type,
                                           Eigen::Ref<Eigen::VectorXd> opt_torque,
                                           const bool time_verbose=false);
                /**
                 * @brief BackupCBFStep along a cubic between the initial and the desired pose over the duration, as
                 *        QPIDCubic.
                 */
                virtual bool BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque,
                                            std::string& time_verbose);
                virtual bool BackupCBFCubic(const std::map<std::string, TaskSpaceData>& link_task_data,
                                            const double& duration,
                                            const BackupCBFType type,
                                            Eigen::Ref<Eigen::VectorXd> opt_torque,
                                            const bool time_verbose=false);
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
                 * @brief Set up the nonlinear robust internal-loop compensator (NRIC.h).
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
                 *        the QPID and backup CBF calls of the next cycle act on its nominal state, which replaces
                 *        the measured state written by updateState.
                 * @param tau_n   (Eigen::VectorXd) The controller's torques, gravity included.
                 * @param tau_out (Eigen::VectorXd) Output torques to apply, gravity included.
                 */
                void NRIC(const Eigen::Ref<const VectorXd>& tau_n, Eigen::Ref<Eigen::VectorXd> tau_out);
                /** @brief The compensator's nominal state. */
                const VectorXd& getNRICNominalPosition() const;
                const VectorXd& getNRICNominalVelocity() const;

                int getDof() const { return dof_; }

            protected:
                double dt_;                                          // Control time step in seconds.
                int dof_;                                            // Total degrees of freedom.
                std::shared_ptr<Manipulator::RobotData> robot_data_; // Shared pointer to the robot data class.

                std::map<std::string, Vector6d> link_IK_Kp_task_;
                std::map<std::string, Vector6d> link_ID_Kp_task_;
                std::map<std::string, Vector6d> link_ID_Kv_task_;

                // Joint space gains
                VectorXd Kp_joint_;
                VectorXd Kv_joint_;

                // QP solvers
                std::unique_ptr<Manipulator::QPIK> QP_mani_IK_;
                std::unique_ptr<Manipulator::QPID> QP_mani_ID_;

                // HQP solvers
                std::unique_ptr<Manipulator::HQPIK> HQP_mani_IK_;
                std::unique_ptr<Manipulator::HQPID> HQP_mani_ID_;

                // QP backend shared by all four solvers above
                QP::SolverType qp_solver_ = QP::SolverType::DAQP;

                // Backup CBF
                std::unique_ptr<Manipulator::BackupCBF> backup_cbf_;
                std::map<std::string, Vector6d> backup_cbf_w_tracking_;
                VectorXd backup_cbf_w_vel_damping_, backup_cbf_w_acc_damping_;
                int backup_cbf_cpu_ = -1;
                bool backup_cbf_realtime_ = false;

                // the compensator and the measured state of this control cycle
                std::unique_ptr<Manipulator::NRIC> nric_;
                bool nric_stepped_ = false;                  // the compensator stepped in the last cycle
                VectorXd control_q_, control_qdot_;          // the state this controller acts on
                VectorXd measured_q_, measured_qdot_;
                std::pair<VectorXd,VectorXd> measured_torque_limit_;

                /**
                 * @brief The state of this control cycle: at a new cycle (a state written by updateState), the measured
                 *        state is kept and, if the compensator stepped in the previous cycle, replaced by its nominal state.
                 */
                void prepareControlState();

                /**
                 * @brief Internal CLIK overload that receives desired task velocities directly.
                 */
                virtual bool CLIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  const Eigen::Ref<const VectorXd>& null_qdot);
                /**
                 * @brief Internal OSF overload that receives desired task accelerations directly.
                 */
                virtual bool OSF(const std::map<std::string, Vector6d>& link_xddot_target,
                                 Eigen::Ref<Eigen::VectorXd> opt_torque,
                                 const Eigen::Ref<const VectorXd>& null_torque);
                /**
                 * @brief Internal QPIK overload that stores QP timing information in a string.
                 */
                virtual bool QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of QPIK with legacy bool argument.
                 */
                virtual bool QPIK(const std::map<std::string, Vector6d>& link_xdot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                  const bool time_verbose=false);
                /**
                 * @brief Internal QPID overload that stores QP timing information in a string.
                 */
                virtual bool QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of QPID with legacy bool argument.
                 */
                virtual bool QPID(const std::map<std::string, Vector6d>& link_xddot_target,
                                  Eigen::Ref<Eigen::VectorXd> opt_torque,
                                  const bool time_verbose=false);
                /**
                 * @brief Internal HQPIK overload that stores QP timing information in a string.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of HQPIK with legacy bool argument.
                 */
                virtual bool HQPIK(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_qdot,
                                   const bool time_verbose=false);
                /**
                 * @brief Internal HQPID overload that stores QP timing information in a string.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   std::string& time_verbose);
                /**
                 * @brief Internal compatibility overload of HQPID with legacy bool argument.
                 */
                virtual bool HQPID(const std::vector<std::map<std::string, Vector6d>>& task_hierarchy,
                                   Eigen::Ref<Eigen::VectorXd> opt_torque,
                                   const bool time_verbose=false);
        };
    } // namespace Manipulator
} // namespace drc
