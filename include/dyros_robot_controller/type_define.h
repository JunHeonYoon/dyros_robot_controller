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
#include <string>
#include <vector>
#include <Eigen/Dense>
#include "math_type_define.h"

using namespace Eigen;

namespace drc
{
    namespace Mobile
    {
        /// @brief Enum class defining the type of mobile drive system. (Differential, Mecanum, Caster)
        enum class DriveType 
        {
            Differential, // Differential drive (2-wheel)
            Mecanum,      // Mecanum wheel drive
            Caster        // Caster-based omnidirectional drive
        };

        /**
         * @brief Kinematic parameters for a mobile robot base.
         * 
         * This structure contains geometry and dynamic constraints for various mobile base types 
         * (Differential, Mecanum, or Caster). 
         * 
         * Required fields and valid values vary depending on the selected drive type:
         *
         * @param type              (RobotData::Mobile::DriveType) [Required] Drive type of the mobile base. Must be one of:
         *                          - DriveType::Differential
         *                          - DriveType::Mecanum
         *                          - DriveType::Caster
         *
         * @param wheel_radius      (double) [Required] Radius of the wheels [m]
         * @param max_lin_speed     [Optional] Maximum linear speed in m/s. Default = 2.0.
         *
         * @param max_ang_speed     (double) [Optional] Maximum angular speed in rad/s. Default = 2.0.
         *
         * @param max_lin_acc       (double) [Optional] Maximum linear acceleration in m/s². Default = 2.0.
         *
         * @param max_ang_acc       (double) [Optional] Maximum angular acceleration in rad/s². Default = 2.0.
         *
         * @param base_width        (double) [Required if type == DriveType::Differential]
         *                          Distance between left and right wheels [m].
         *
         * @param roller_angles     (std::vector<double>) [Required if type == DriveType::Mecanum]
         *                          Vector of roller angles [rad] between base and wheel frame.
         *
         * @param base2wheel_positions 
         *                          (std::vector<Eigen::Vector2d>) [Required if type == DriveType::Mecanum or Caster]
         *                          Positions of wheels relative to base frame [m].
         *
         * @param base2wheel_angles (std::vector<double>) [Required if type == DriveType::Mecanum or Caster]
         *                          Orientation angle of each wheel relative to base frame [rad].
         *
         * @param wheel_offset      (double) [Required if type == DriveType::Caster]
         *                          Offset from caster joint rotation axis to wheel center [m].
        */
        struct KinematicParam
        {
            DriveType type;

            double wheel_radius;       // Radius of the wheels [m]
            double max_lin_speed = 2;  // Maximum linear speed of the robot (m/s)
            double max_ang_speed = 2;  // Maximum angular speed of the robot (rad/s)
            double max_lin_acc   = 2;  // Maximum linear acceleration of the robot (m/s^2)
            double max_ang_acc   = 2;  // Maximum angular acceleration of the robot (rad/s^2)
            double base_width; // Distance between the left and right wheels [m]
            std::vector<double> roller_angles;          // Angles of the rollers wrt the wheels [rad]
            std::vector<Vector2d> base2wheel_positions; // Positions of the wheels in the robot frame [x,y] [m]
            std::vector<double> base2wheel_angles;      // Angles of the wheels in the robot frame [rad]
            double wheel_offset;                        // Offset from the rotaiting axis to the wheel [m]
        };
    }

    namespace Manipulator
    {
        /**
         * @brief Parameters of the nonlinear robust internal-loop compensator (NRIC).
         */
        struct NRICParam
        {
            double kr = 0.0;            // Gain of the auxiliary torque, per unit of the arm's inertia
            double kp = 0.0;            // Proportional gain on the position error
            double ki = 0.0;            // Integral gain on the position error
            double inertia_floor = 0.0; // Lower bound on the inertia that scales K_r
            double reset_error = 0.0;   // Position error [rad] beyond which the nominal state is reset (0: never)
        };

        /**
         * @brief Coefficients of the margins of the backup CBF for one type of constraints.
         *
         * They are calibrated by RobotController::calibrateBackupCBFParam. They are valid if they are finite,
         * c_disc, c_reuse_1 and c_reuse_2 are not negative and L_w is positive; a type of constraints whose
         * coefficients are not valid, such as the initial zeros, is not applied.
         */
        struct BackupCBFCoeff
        {
            double c_disc = 0.0;    // eps_disc  = c_disc * Delta_s_max
            double c_reuse_1 = 0.0; // eps_reuse = c_reuse_1 * ||delta_x|| * ||w||_1 + c_reuse_2 * ||delta_x||^2
            double c_reuse_2 = 0.0;
            double L_w = 0.0;       // |G * w| <= L_w * ||w||_2: a condition with h > 1.1 * L_w * w_bar * T_c is omitted
        };

        /**
         * @brief Parameters of the backup CBF for manipulators.
         */
        struct BackupCBFParam
        {
            int N = 0;                           // Number of backup time instances: N_max of MULTI_RATE, N of SINGLE_RATE
            double rho = 0.0;                    // Radius of the reuse region R(x_r) of MULTI_RATE
            std::vector<std::string> task_links; // Links whose manipulability is constrained

            // calibrated coefficients of the margins of each type of constraints
            BackupCBFCoeff joint_position;       // Joint position limits
            BackupCBFCoeff joint_velocity;       // Joint velocity limits
            BackupCBFCoeff manipulability;       // Manipulability of the task links
            BackupCBFCoeff self_collision;       // Self collision
        };

        /**
         * @brief Result of minimum distance computation between links.
         *
         * Used for self-collision avoidance or proximity monitoring.
         * This structure contains the minimum distance between robot links and its sensitivity
         * (gradient and time derivative) with respect to the joint configuration.
         *
         * @param distance   (double)   Minimum distance between any two links (in meters).
         * @param grad       (VectorXd) Gradient of the minimum distance with respect to joint positions q.
         * @param grad_dot   (VectorXd) Time derivative of grad.
        */
        struct MinDistResult
        {
            double   distance;  // Minimum distance [m]
            VectorXd grad;      // Gradient of distance w.r.t. joint positions
            VectorXd grad_dot;  // Time derivative of gradient

            /**
             * @brief Initializes all fields to zero with given joint size.
             * @param size Number of joints
             */
            void setZero(const int size)
            {
                distance = 0;
                grad.setZero(size);
                grad_dot.setZero(size);
            }
        };

         /**
         * @brief Signed distance and its joint-space gradient for ONE collision pair (as opposed to only the global minimum).
         * @param distance    (double)   Signed distance for this pair [m].
         * @param grad        (VectorXd) d(distance)/dq for this pair (total_dof).
         * @param grad_dot    (VectorXd) Time derivative of grad (optional).
         * @param pair_index  (int)      Index into geom_model_.collisionPairs.
         * @param link1,link2 (string)   Names of the two geometry objects.
         */
        struct PairDistResult
        {
            double   distance = 0.0;
            VectorXd grad;
            VectorXd grad_dot;
            int      pair_index = -1;
            int      link1_id = -1, link2_id = -1;
            std::string link1, link2;

            void setZero(const int size)
            {
                distance = 0.0;
                grad.setZero(size);
                grad_dot.setZero(size);
                pair_index = -1;
                link1.clear(); link2.clear();
            }
        };

        /**
         * @brief All-pairs signed distances with gradients: one result per link
         *        pair, or one per pair of vertices of every collision pair (see
         *        computeAllPairDistances). `min_index` marks the globally
         *        closest pair (its distance equals MinDistResult::distance); it is -1
         *        when that pair is farther than the broadphase margin and has no result.
         */
        struct AllPairDistResult
        {
            std::vector<PairDistResult> results;
            int    min_index = -1;
            double min_distance = 0.0;
        };

        /**
         * @brief Result of manipulability metric computation.
         *
         * This structure stores the scalar manipulability index
         * and its sensitivity with respect to joint positions.
         *
         * @param manipulability (double)   Scalar value representing manipulability.
         * @param grad           (VectorXd) Gradient of manipulability with respect to joint positions q.
         * @param grad_dot       (VectorXd) Time derivative of grad.
        */
        struct ManipulabilityResult
        {
            double   manipulability; // Scalar manipulability measure
            VectorXd grad;           // Gradient of manipulability w.r.t. joint positions
            VectorXd grad_dot;       // Time derivative of the gradient

            /**
             * @brief Initializes all fields to zero with given joint size.
             * @param size Number of joints
             */
            void setZero(const int size)
            {
                manipulability = 0;
                grad.setZero(size);
                grad_dot.setZero(size);
            }
        };
    }

    namespace MobileManipulator
    {
        using Manipulator::NRICParam;
        using Manipulator::BackupCBFCoeff;

        /**
         * @brief Parameters of the backup CBF for mobile manipulators.
         */
        struct BackupCBFParam : Manipulator::BackupCBFParam
        {
            BackupCBFCoeff base_position;        // Base position limits (virtual joints of the URDF)
            BackupCBFCoeff base_velocity;        // Base velocity limits
        };

        /**
         * @brief Index offsets used in unified joint state vectors.
         *
         * In a mobile manipulator system, the full joint vector is typically composed of:
         * - Virtual joints (e.g., floating base or task-space constraints)
         * - Manipulator joints (e.g., 7-DOF arm)
         * - Mobile base joints (e.g., wheel actuators)
         *
         * This struct defines the starting indices of each group within a single concatenated joint vector.
         *
         * @param virtual_start (int) Index at which virtual joints start in the full joint vector.
         * @param mani_start    (int) Index at which manipulator joints start.
         * @param mobi_start    (int) Index at which mobile wheel joints start.
        */
        struct JointIndex
        {
            int virtual_start; // Index where virtual joints start (e.g., floating base)
            int mani_start;    // Index where manipulator joints start
            int mobi_start;    // Index where mobile wheel joints start
        };

         /**
         * @brief Index offsets used in unified actuator vectors.
         *
         * The actuator vector (e.g., torque, effort, command) may be composed of manipulator actuators
         * and mobile base actuators. This struct defines the starting indices of each group within that vector.
         *
         * @param mani_start (int) Index at which manipulator actuator commands (e.g., torques) begin.
         * @param mobi_start (int) Index at which mobile wheel actuator commands begin.
        */
        struct ActuatorIndex
        {
            int mani_start;    // Index where manipulator actuators start
            int mobi_start;    // Index where mobile wheel actuators start
        };
    } // namespace MobileManipulator

    /**
     * @brief Task-space state and trajectory information for a robot link or frame.
     *
     * This structure stores current, initial, and desired task-space states (pose,
     * velocity, and acceleration). It is used for task-space control, trajectory
     * tracking, and logging.
     *
     * @param x                  (Affine3d)   Current pose of the frame.
     * @param xdot               (Vector6d)   Current task-space velocity [v, w].
     * @param xddot              (Vector6d)   Current task-space acceleration.
     *
     * @param x_init             (Affine3d)   Initial pose (snapshot taken when motion begins).
     * @param xdot_init          (Vector6d)   Initial velocity.
     * @param xddot_init         (Vector6d)   Initial acceleration.
     *
     * @param x_desired          (Affine3d)   Desired pose for task-space control.
     * @param xdot_desired       (Vector6d)   Desired task-space velocity.
     * @param xddot_desired      (Vector6d)   Desired task-space acceleration.
     * 
     * @param current_time       (double)     Current time.
     * @param control_start_time (double)     Initial control time.
     *
     * @note Use setInit() to store current values into the *_init fields.
     * @note Use setDesired() to store current values into the *_desired fields.
     * @note Use setZero() to reset all fields to identity or zero.
     */
    struct TaskSpaceData
    {
        Affine3d x;
        Vector6d xdot; // [v, w]
        Vector6d xddot;

        Affine3d x_init;
        Vector6d xdot_init;
        Vector6d xddot_init;

        Affine3d x_desired;
        Vector6d xdot_desired;
        Vector6d xddot_desired;
        
        double current_time{0.0};
        double control_start_time{0.0};

        /**
         * @brief Reset all pose and derivative data to zero/identity.
         *
         * @note Sets x, x_init, x_desired to identity transform.
         * @note Sets all twist and acceleration vectors to zero.
         */
        void setZero()
        {
            x.setIdentity();
            xdot.setZero();
            xddot.setZero();

            x_init.setIdentity();
            xdot_init.setZero();
            xddot_init.setZero();

            x_desired.setIdentity();
            xdot_desired.setZero();
            xddot_desired.setZero();

            current_time = 0.0;
            control_start_time = 0.0;
        }

        /**
         * @brief Convenience function that returns a zero-initialized TaskSpaceData.
         *
         * @return (TaskSpaceData) New instance with all fields zeroed.
         */
        static TaskSpaceData Zero()
        {
            TaskSpaceData result;
            result.setZero();
            return result;
        }

        /**
         * @brief Store the current task-space state into the *_init fields.
         *
         * @note Typical usage: call at the start of a motion or trajectory.
         */
        void setInit()
        {
            x_init = x;
            xdot_init = xdot;
            xddot_init = xddot;
            control_start_time = current_time;
        }

        /**
         * @brief Store the current task-space state into the *_desired fields.
         *
         * @note Often used when updating the reference trajectory in controllers.
         */
        void setDesired()
        {
            x_desired = x; 
            xdot_desired = xdot; 
            xddot_desired = xddot; 
        }
    };
} // namespace drc