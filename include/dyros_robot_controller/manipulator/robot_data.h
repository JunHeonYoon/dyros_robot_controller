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
#include <vector>
#include <string>
#include <tuple>
#include <mutex>
#include <shared_mutex>
#include <Eigen/Dense>
#include <math.h>
#include <filesystem>
#include <unordered_set>

#include <memory>

#include "math_type_define.h"

#include "dyros_robot_controller/type_define.h"

using namespace Eigen;

namespace drc
{
    namespace Manipulator
    {
        /**
         * @brief Opaque holder for this library's pinocchio state.
         *
         * Defined only in src/pinocchio_impl.h, which is not installed, so that
         * pinocchio's types never reach a consumer's translation units. Sharing them
         * would force every consumer onto the exact pinocchio this library was built
         * against: the types appear in class layouts, and a mismatch produces no
         * diagnostic — just garbage model sizes and a std::bad_alloc or heap
         * corruption at runtime.
         */
        struct PinocchioData;

        static constexpr double JOINT_FRICTION_VELOCITY = 0.01; // joint velocity over which the joint friction torque builds up [rad/s]

        /**
         * @brief Abstract base class for manipulator robot data.
         * 
         * This class provides a general interface and shared logic for manipulators.
         * It supports state update, forward kinematics, dynamics computation and
         * Jacobian, minimum distance and manipulability calculation based on the specified kinematic parameters.
         */
        class RobotData
        {
            public:
                EIGEN_MAKE_ALIGNED_OPERATOR_NEW
                /**
                 * @brief Constructor.
                 * @param dt            (double) Control loop time step in seconds.
                 * @param urdf_source   (std::string) URDF file path or URDF XML string (when use_xml is true).
                 * @param srdf_source   (std::string) SRDF file path or SRDF XML string (when use_xml is true).
                 * @param packages_path (std::string) Path to the packages directory.
                 * @param use_xml       (bool) If true, treat URDF/SRDF inputs as XML strings.
                 */
                RobotData(const double dt,
                          const std::string& urdf_source,
                          const std::string& srdf_source="",
                          const std::string& packages_path="",
                          const bool use_xml=false);

            public:
                /**
                 * @brief Destructor.
                 *
                 * Declared here and defined in the .cpp on purpose: PinocchioData is
                 * incomplete in this header, so the unique_ptr below can only be
                 * destroyed where the definition is visible.
                 */
                virtual ~RobotData();

            protected:
                /** @brief Default constructor for proxy subclasses only (no pinocchio model built). */
                RobotData();

            public:
                /**
                 * @brief Update the state of the manipulator.
                 * @param q     (Eigen::VectorXd) Joint positions.
                 * @param qdot  (Eigen::VectorXd) Joint velocities.
                 * @return (bool) True if state update is successful.
                */            
                virtual bool updateState(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot);
                /**
                 * @brief Prints debug information.
                 * @return (std::string) Debug information.
                 */
                virtual std::string getVerbose() const;
                // ================================ Compute Functions ================================
                // Joint space 
                /**
                 * @brief Compute the mass matrix of the manipulator.
                 * @param q (Eigen::VectorXd) Joint positions.
                 * @return (Eigen::MatrixXd) Mass matrix of the manipulator.
                 */
                virtual MatrixXd computeMassMatrix(const Eigen::Ref<const VectorXd>& q);
                /**
                 * @brief Compute the gravity vector of the manipulator.
                 * @param q (Eigen::VectorXd) Joint positions.
                 * @return (Eigen::VectorXd) Gravity vector of the manipulator.
                 */
                virtual VectorXd computeGravity(const Eigen::Ref<const VectorXd>& q);
                /**
                 * @brief Compute the coriolis vector of the manipulator.
                 * @param q     (Eigen::VectorXd) Joint positions.
                 * @param qdot  (Eigen::VectorXd) Joint velocities.
                 * @return (Eigen::VectorXd) Coriolis vector of the manipulator.
                 */
                virtual VectorXd computeCoriolis(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot);
                /**
                 * @brief Compute the nonlinear effects vector of the manipulator.
                 * @param q     (Eigen::VectorXd) Joint positions.
                 * @param qdot  (Eigen::VectorXd) Joint velocities.
                 * @return (Eigen::VectorXd) Nonlinear effects vector of the manipulator.
                 */
                virtual VectorXd computeNonlinearEffects(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot);
                
                // Task space
                /**
                 * @brief Compute the pose of the link in the task space.
                 * @param q         (Eigen::VectorXd) Joint positions.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::Affine3d) Pose of the link in the task space.
                 */
                virtual Affine3d computePose(const Eigen::Ref<const VectorXd>& q, const std::string& link_name);
                /**
                 * @brief Compute the Jacobian of the link.
                 * @param q         (Eigen::VectorXd) Joint positions.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::MatrixXd) Jacobian of the link.
                 */
                virtual MatrixXd computeJacobian(const Eigen::Ref<const VectorXd>& q, const std::string& link_name);
                /**
                 * @brief Compute the Jacobian time variation of the link.
                 * @param q         (Eigen::VectorXd) Joint positions.
                 * @param qdot      (Eigen::VectorXd) Joint velocities.
                 * @param link_name (std::string) Name of the link.
                 * @return (MatrixXd) Jacobian time variation of the link.
                 */
                virtual MatrixXd computeJacobianTimeVariation(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const std::string& link_name);
                /**
                 * @brief Compute the velocity of the link in the task space.
                 * @param q         (Eigen::VectorXd) Joint positions.
                 * @param qdot      (Eigen::VectorXd) Joint velocities.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::VectorXd) Velocity of the link in the task space.
                 */
                virtual VectorXd computeVelocity(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const std::string& link_name);
                /**
                 * @brief Compute the minimum pairwise distance between the robot's collision meshes and (optionally) its time variations.
                 * @param q             (Eigen::VectorXd) Joint positions.
                 * @param qdot          (Eigen::VectorXd) Joint velocities.
                 * @param with_grad     (bool) If true, computes the gradient of the minimum distance.
                 * @param with_graddot  (bool) If true, computes the gradient time variation of the minimum distance.
                 * @param verbose       (bool) If true, prints the closest pair of links and their minimum distance.
                 * @return (MinDistResult) Minimum distance result containing distance, gradient, and gradient time variation.
                 */
                
                virtual MinDistResult computeMinDistance(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const bool verbose);
                /**
                 * @brief Compute the signed distance and joint-space gradient for EVERY collision pair (not only the global minimum). 
                 *
                 * With is_per_link = false a pair is separated by a plane with the normal vector n between its closest points. Every
                 * result is n'*(p2 - p1) - r1 - r2 of a vertex p1 of the first and a vertex p2 of the second geometry (sphere: its
                 * center, capsule and cylinder: the ends of the axis, box: its corners, mesh: its closest point). The smallest one is
                 * the distance of the pair (cylinder: at most 5 % of its radius smaller), and the distance stays positive while all of
                 * them are positive for a constant n. grad_dot is exact for a constant n. Vertices more than 0.3 m apart along n are left out.
                 *
                 * @param q             (VectorXd) Joint positions.
                 * @param qdot          (VectorXd) Joint velocities.
                 * @param with_grad     (bool) If true, computes each pair's grad.
                 * @param with_graddot  (bool) If true, computes each pair's grad_dot.
                 * @param is_per_link   (bool) True: one minimum-distance result per link pair. False: one result per pair of vertices of every primitive pair.
                 * @return (AllPairDistResult) Per-pair distances result containing distance, gradient, and gradient time variation.
                 */
                virtual AllPairDistResult computeAllPairDistances(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot , const bool is_per_link = true);
                /**
                 * @brief Compute the manipulability of the link (which indicates how well the link can move at current joint configuration) and (optionally) its time variations.
                 * @param q             (Eigen::VectorXd) Joint positions.
                 * @param qdot          (Eigen::VectorXd) Joint velocities.
                 * @param with_grad     (bool) If true, computes the gradient of the manipulability.
                 * @param with_graddot  (bool) If true, computes the gradient time variation of the manipulability.
                 * @param link_name     (std::string) Name of the link.
                 * @return (ManipulabilityResult) Manipulability result containing manipulability, gradient, and gradient time variation.
                 */
                virtual ManipulabilityResult computeManipulability(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const std::string& link_name);
                
                // ================================ Get Functions ================================
                /**
                 * @brief Get the configured URDF source path.
                 * @return (std::string) URDF path string.
                 */
                const std::string getURDFPath() const {return urdf_path_;}
                /**
                 * @brief Get the configured SRDF source path.
                 * @return (std::string) SRDF path string.
                 */
                const std::string getSRDFPath() const {return srdf_path_;}
                /**
                 * @brief Get the configured package search path.
                 * @return (std::string) Package path string.
                 */
                const std::string getPackagePath() const {return packages_path_;}
                /**
                 * @brief Get control time step.
                 * @return (double) Control loop time step in seconds.
                 */
                double getDt() const {return dt_;}

                // Link frames (BODY)
                /**
                 * @brief Get all link frame names discovered from the model.
                 * @return (std::vector<std::string>) Link frame name list.
                 */
                const std::vector<std::string>& getLinkFrameVector() const { return link_frame_names_; }
                /**
                 * @brief Check whether a link frame exists in the model.
                 * @param name (std::string) Link frame name.
                 * @return (bool) True if the link frame exists.
                 */
                bool hasLinkFrame(const std::string& name) const;

                // Joint frames (JOINT)
                /**
                 * @brief Get all joint frame names discovered from the model.
                 * @return (std::vector<std::string>) Joint frame name list.
                 */
                const std::vector<std::string>& getJointFrameVector() const { return joint_frame_names_; }
                /**
                 * @brief Check whether a joint frame exists in the model.
                 * @param name (std::string) Joint frame name.
                 * @return (bool) True if the joint frame exists.
                 */
                bool hasJointFrame(const std::string& name) const;
                /**
                 * @brief Get all joint names, excluding the universe joint.
                 * @return (std::vector<std::string>) List of joint names.
                 */
                const std::vector<std::string>& getJointNames() const;
                /**
                 * @brief Get the start index of the given joint in the generalized position vector q.
                 * @param name (std::string) Joint name.
                 * @return (int) Start index in q. Returns -1 if no joint with the given name exists.
                 */
                virtual int getJointQIndex(const std::string& name);

                /**
                 * @brief Get the start index of the given joint in the generalized velocity vector v.
                 * @param name (std::string) Joint name.
                 * @return (int) Start index in v. Returns -1 if no joint with the given name exists.
                 */
                virtual int getJointVIndex(const std::string& name);

                // Root link (base link default)
                /**
                 * @brief Get the root link name of the current robot model.
                 * @return (std::string) Root link name.
                 */
                const std::string& getRootLinkName() const { return root_link_name_; }

                /**
                 * @brief Get the degrees of freedom of the manipulator.
                 * @return (int) Degrees of freedom of the manipulator.
                 */
                virtual int getDof() const {return dof_;}

                // Joint space
                /**
                 * @brief Get the joint positions of the manipulator.
                 * @return (Eigen::VectorXd) Joint positions of the manipulator.
                 */
                virtual VectorXd getJointPosition() const {return q_;}
                /**
                 * @brief Get the joint velocities of the manipulator.
                 * @return (Eigen::VectorXd) Joint velocities of the manipulator.
                 */
                virtual VectorXd getJointVelocity() const {return qdot_;}
                /**
                 * @brief Get lower and upper joint position limits of the manipulator.
                 * @param margin_ratio (double) Margin on each side of the limits, ratio of the joint range in [0, 0.5). 0.1 moves both limits inward by 10 % of the range.
                 * @return (std::pair<Eigen::VectorXd, Eigen::VectorXd>) Joint position limits (lower, upper) of the manipulator.
                 */
                virtual std::pair<VectorXd,VectorXd> getJointPositionLimit(const double margin_ratio = 0.0) const {return limitWithMargin(q_lb_, q_ub_, margin_ratio);}
                /**
                 * @brief Get lower and upper joint velocity limits of the manipulator.
                 * @param margin_ratio (double) Margin on each side of the limits, ratio of the joint range in [0, 0.5). 0.1 moves both limits inward by 10 % of the range.
                 * @return (std::pair<Eigen::VectorXd, Eigen::VectorXd>) Joint velocity limits (lower, upper) of the manipulator.
                 */
                virtual std::pair<VectorXd,VectorXd> getJointVelocityLimit(const double margin_ratio = 0.0) const {return limitWithMargin(qdot_lb_, qdot_ub_, margin_ratio);}
                /**
                 * @brief Get lower and upper joint acceleration limits of the manipulator.
                 * @param margin_ratio (double) Margin on each side of the limits, ratio of the joint range in [0, 0.5). 0.1 moves both limits inward by 10 % of the range.
                 * @return (std::pair<Eigen::VectorXd, Eigen::VectorXd>) Joint acceleration limits (lower, upper) of the manipulator.
                 */
                virtual std::pair<VectorXd,VectorXd> getJointAccelerationLimit(const double margin_ratio = 0.0) const {return limitWithMargin(qddot_lb_, qddot_ub_, margin_ratio);}
                /**
                 * @brief Get lower and upper joint jerk limits of the manipulator.
                 * @param margin_ratio (double) Margin on each side of the limits, ratio of the joint range in [0, 0.5). 0.1 moves both limits inward by 10 % of the range.
                 * @return (std::pair<Eigen::VectorXd, Eigen::VectorXd>) Joint jerk limits (lower, upper) of the manipulator.
                 */
                virtual std::pair<VectorXd,VectorXd> getJointJerkLimit(const double margin_ratio = 0.0) const {return limitWithMargin(jerk_lb_, jerk_ub_, margin_ratio);}
                /**
                 * @brief Get lower and upper joint effort limits of the manipulator.
                 * @param margin_ratio (double) Margin on each side of the limits, ratio of the joint range in [0, 0.5). 0.1 moves both limits inward by 10 % of the range.
                 * @return (std::pair<Eigen::VectorXd, Eigen::VectorXd>) Joint torque limits (lower, upper) of the manipulator; with
                 *         setEffortLimitWithoutGravity(true), the limits of the torque at the current state, the gravity added.
                 */
                virtual std::pair<VectorXd,VectorXd> getJointEffortLimit(const double margin_ratio = 0.0) const
                {
                    auto torque_limit = limitWithMargin(torque_lb_, torque_ub_, margin_ratio);
                    if(effort_limit_without_gravity_)
                    {
                        torque_limit.first += g_;
                        torque_limit.second += g_;
                    }
                    return torque_limit;
                }
                /**
                 * @brief Select whether the joint effort limit is applied to the torque without gravity.
                 * @param without_gravity (bool) If true, tau_min <= tau - g <= tau_max (the robot adds the gravity torque itself);
                 *                        if false (default), tau_min <= tau <= tau_max.
                 */
                virtual void setEffortLimitWithoutGravity(const bool without_gravity) {effort_limit_without_gravity_ = without_gravity;}
                /**
                 * @brief Get whether the joint effort limit is applied to the torque without gravity.
                 * @return (bool) True if the limit is applied to the torque without gravity.
                 */
                virtual bool getEffortLimitWithoutGravity() const {return effort_limit_without_gravity_;}
                /**
                 * @brief Set the acceleration limits of joints by name. A joint that is not given keeps the limits read from the URDF.
                 * @note Temporary: a URDF carries acceleration limits only from version 1.2, which the URDF tools of ROS 2 Humble
                 *       do not read. To be removed once they do. Call it before the robot controller is created.
                 * @param joint_limits (std::vector<std::tuple<std::string, double, double>>) Joint name with its lower and upper acceleration limits.
                 *                     A name that is not a joint of the model is ignored with a warning.
                 */
                virtual void setJointAccelerationLimit(const std::vector<std::tuple<std::string, double, double>>& joint_limits);
                /**
                 * @brief Set the armature of joints by name: the inertia of the actuator seen at the joint, which is added to the
                 *        diagonal of the mass matrix. A joint that is not given keeps its armature, zero unless it was set.
                 * @note Call it before the robot controller is created.
                 * @param joint_armature (std::vector<std::pair<std::string, double>>) Joint name with its armature [kg m^2].
                 *                       A name that is not a joint of the model or a negative value is ignored with a warning.
                 */
                virtual void setJointArmature(const std::vector<std::pair<std::string, double>>& joint_armature);
                /**
                 * @brief Set the damping of joints by name: the torque damping * qdot, which is added to the nonlinear effects.
                 *        A joint that is not given keeps its damping, zero unless it was set.
                 * @note Call it before the robot controller is created.
                 * @param joint_damping (std::vector<std::pair<std::string, double>>) Joint name with its damping [N m s/rad].
                 *                      A name that is not a joint of the model or a negative value is ignored with a warning.
                 */
                virtual void setJointDamping(const std::vector<std::pair<std::string, double>>& joint_damping);
                /**
                 * @brief Set the friction of joints by name: the torque friction * tanh(qdot / JOINT_FRICTION_VELOCITY), which is
                 *        added to the nonlinear effects. A joint that is not given keeps its friction, zero unless it was set.
                 * @note Call it before the robot controller is created.
                 * @param joint_friction (std::vector<std::pair<std::string, double>>) Joint name with its friction [N m].
                 *                       A name that is not a joint of the model or a negative value is ignored with a warning.
                 */
                virtual void setJointFriction(const std::vector<std::pair<std::string, double>>& joint_friction);
                /**
                 * @brief Get the armature of the joints.
                 * @return (std::vector<std::pair<std::string, double>>) Joint name with its armature [kg m^2], for every joint.
                 */
                virtual std::vector<std::pair<std::string, double>> getJointArmature() const;
                /**
                 * @brief Get the damping of the joints.
                 * @return (std::vector<std::pair<std::string, double>>) Joint name with its damping [N m s/rad], for every joint.
                 */
                virtual std::vector<std::pair<std::string, double>> getJointDamping() const;
                /**
                 * @brief Get the friction of the joints.
                 * @return (std::vector<std::pair<std::string, double>>) Joint name with its friction [N m], for every joint.
                 */
                virtual std::vector<std::pair<std::string, double>> getJointFriction() const;
                /**
                 * @brief Get the mass matrix of the manipulator.
                 * @return (Eigen::MatrixXd) Mass matrix of the manipulator.
                 */
                virtual MatrixXd getMassMatrix() const {return M_;}
                /**
                 * @brief Get the inversed mass matrix of the manipulator.
                 * @return (Eigen::MatrixXd) Inversed mass matrix of the manipulator.
                 */
                virtual MatrixXd getMassMatrixInv() const {return M_inv_;}
                /**
                 * @brief Get the coriolis vector of the manipulator.
                 * @return (Eigen::VectorXd) Coriolis vector of the manipulator.
                 */
                virtual VectorXd getCoriolis() const {return c_;}
                /**
                 * @brief Get the gravity vector of the manipulator.
                 * @return (Eigen::VectorXd) Gravity vector of the manipulator.
                 */
                virtual VectorXd getGravity() const {return g_;}
                /**
                 * @brief Get the nonlinear effects vector of the manipulator.
                 * @return (Eigen::VectorXd) Nonlinear effects vector of the manipulator.
                 */
                virtual VectorXd getNonlinearEffects() const {return NLE_;}

                // Task space
                /**
                 * @brief Get the pose of the link in the task space.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::Affine3d) Pose of the link in the task space.
                 */
                virtual Affine3d getPose(const std::string& link_name) const;
                /**
                 * @brief Get the Jacobian of the link.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::MatrixXd) Jacobian of the link.
                 */
                virtual MatrixXd getJacobian(const std::string& link_name);
                /**
                 * @brief Get the Jacobian time variation of the link.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::MatrixXd) Jacobian time variation of the link.
                 */
                virtual MatrixXd getJacobianTimeVariation(const std::string& link_name); 
                /**
                 * @brief Get the velocity of the link in the task space.
                 * @param link_name (std::string) Name of the link.
                 * @return (Eigen::VectorXd) Velocity of the link in the task space.
                 */
                virtual VectorXd getVelocity(const std::string& link_name);
                /** @brief Number of collision pairs (size of the per-pair result).
                 * @return (int) Number of collision pairs
                */
                virtual int getNumCollisionPairs() const;
                /**
                 * @brief Get the minimum pairwise distance between the robot's collision meshes and (optionally) its time variations.
                 * @param with_grad     (bool) If true, get the gradient of the minimum distance.
                 * @param with_graddot  (bool) If true, get the gradient time variation of the minimum distance.
                 * @param verbose       (bool) If true, prints the closest pair of links and their minimum distance.
                 * @return (MinDistResult) Minimum distance result containing distance, gradient, and gradient time variation.
                 */
                virtual MinDistResult getMinDistance(const bool& with_grad, const bool& with_graddot, const bool verbose);
                /**
                 * @brief Get the signed distance and joint-space gradient for EVERY collision pair (not only the global minimum). 
                 * @param with_grad     (bool) If true, get each pair's grad.
                 * @param with_graddot  (bool) If true, get each pair's grad_dot.
                 * @param is_per_link   (bool) True: one minimum-distance result per link pair. False: one result per pair of vertices of every primitive pair.
                 * @return (AllPairDistResult) Per-pair distances result containing distance, gradient, and gradient time variation.
                 */
                virtual AllPairDistResult getAllPairDistances(const bool& with_grad, const bool& with_graddot, const bool is_per_link = true);
                /**
                 * @brief Get the manipulability of the link (which indicates how well the link can move at current joint configuration) and (optionally) its time variations.
                 * @param with_grad     (bool) If true, get the gradient of the manipulability.
                 * @param with_graddot  (bool) If true, get the gradient time variation of the manipulability.
                 * @param link_name     (std::string) Name of the link.
                 * @return (ManipulabilityResult) Manipulability result containing manipulability, gradient, and gradient time variation.
                 */
                virtual ManipulabilityResult getManipulability(const bool& with_grad, const bool& with_graddot, const std::string& link_name);

            protected:
                /**
                 * @brief Update the kinematic parameters of the manipulator.
                 * @param q     (Eigen::VectorXd) Joint positions.
                 * @param qdot  (Eigen::VectorXd) Joint velocities.
                 * @return (bool) True if the update was successful.
                 */
                virtual bool updateKinematics(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot);
                /**
                 * @brief Update the dynamic parameters of the manipulator.
                 * @param q     (Eigen::VectorXd) Joint positions.
                 * @param qdot  (Eigen::VectorXd) Joint velocities.
                 * @return (bool) True if the update was successful.
                 */
                virtual bool updateDynamics(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot);

                std::string urdf_path_;
                std::string srdf_path_;
                std::string packages_path_;
        
                // pinocchio data, kept opaque here — see PinocchioData above.
                // Derived classes in other translation units include
                // src/pinocchio_impl.h and reach the members through pin().
                std::unique_ptr<PinocchioData> pin_;

                /** @brief The pinocchio state. Only usable where PinocchioData is complete. */
                PinocchioData&       pin()       { return *pin_; }
                const PinocchioData& pin() const { return *pin_; }

                /**
                 * @brief Compute the manipulability from the Jacobian, shared by computeManipulability and getManipulability.
                 * @param J           (Eigen::MatrixXd) Jacobian of the link with respect to the manipulator joints.
                 * @param Jdot        (Eigen::MatrixXd) Time variation of J, used only with with_graddot.
                 * @param joint_start (int) Index of the first manipulator joint in the joint velocities of the whole model.
                 */
                ManipulabilityResult manipulability(const MatrixXd& J, const MatrixXd& Jdot, const bool with_grad, const bool with_graddot, const int joint_start);

                // Cached frame name lists
                std::vector<std::string> link_frame_names_;   // URDF <link> names
                std::vector<std::string> joint_frame_names_;  // URDF <joint> names
                std::vector<std::string> joint_names_;         // pinocchio model joint names (excludes universe)

                std::unordered_set<std::string> link_frame_set_;
                std::unordered_set<std::string> joint_frame_set_;

                /**
                 * @brief Move the lower and upper limits inward by margin_ratio of their range. Joints without limits get no margin.
                 */
                static std::pair<VectorXd,VectorXd> limitWithMargin(const VectorXd& lb, const VectorXd& ub, const double margin_ratio);

                std::string root_link_name_;

                int dof_;           // Total degrees of freedom.
                double dt_;         // Control time step in seconds.
                
                // Joint space state
                VectorXd q_;         // Manipulator joint positions.
                VectorXd qdot_;      // Manipulator joint velocities.
                VectorXd q_lb_;      // Lower joint position limits of the manipulator.
                VectorXd q_ub_;      // Upper joint position limits of the manipulator.
                VectorXd qdot_lb_;   // Lower joint velocity limits of the manipulator.
                VectorXd qdot_ub_;   // Upper joint velocity limits of the manipulator.
                VectorXd qddot_lb_;  // Lower joint acceleration limits of the manipulator.
                VectorXd qddot_ub_;  // Upper joint acceleration limits of the manipulator.
                VectorXd jerk_lb_;   // Lower joint jerk limits of the manipulator.
                VectorXd jerk_ub_;   // Upper joint jerk limits of the manipulator.
                VectorXd torque_lb_; // Lower joint effort limits of the manipulator.
                VectorXd torque_ub_; // Upper joint effort limits of the manipulator.
                bool effort_limit_without_gravity_ = false; // The joint effort limits are applied to the torque without gravity.

                // Joint space Dynamics
                MatrixXd M_;        // Mass matrix of the manipulator.
                MatrixXd M_inv_;    // Inversed Mass matrix of the manipulator.
                VectorXd g_;        // Gravity vector of the manipulator.
                VectorXd c_;        // Coriolis vector of the manipulator.
                VectorXd NLE_;      // Nonlinear effects vector of the manipulator.
                VectorXd joint_armature_; // Armature of the joints, added to the diagonal of the mass matrix.
                VectorXd joint_damping_;  // Damping of the joints, its torque is added to the nonlinear effects.
                VectorXd joint_friction_; // Friction of the joints, its torque is added to the nonlinear effects.
        };
    } // namespace Manipulator
} // namespace drc
