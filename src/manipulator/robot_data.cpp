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

#include "dyros_robot_controller/manipulator/robot_data.h"
#include "pinocchio_impl.h"
#include <cmath>
#include <sstream>

namespace drc
{
    namespace Manipulator
    {
        // Out-of-line on purpose: PinocchioData is incomplete in the public header,
        // so unique_ptr<PinocchioData> can only be created and destroyed here.
        RobotData::RobotData()
        : pin_(new PinocchioData())
        {
        }

        RobotData::~RobotData() = default;

        RobotData::RobotData(const double dt,
                             const std::string& urdf_source,
                             const std::string& srdf_source,
                             const std::string& packages_path,
                             const bool use_xml)
        : pin_(new PinocchioData()),
          dt_(dt), urdf_path_(urdf_source), srdf_path_(srdf_source), packages_path_(packages_path)
        {
            if (use_xml)
            {
                if (urdf_source.empty())
                {
                    std::cerr << "\033[31m" << "[dyros_robot_controller] URDF XML is empty!" << "\033[0m" << std::endl;
                    std::exit(EXIT_FAILURE);
                }

                std::cout << "[dyros_robot_controller] URDF XML loaded successfully!" << std::endl;
                pinocchio::urdf::buildModelFromXML(urdf_source, pin().model, /*verbose=*/false);
            }
            else
            {
                if (std::filesystem::exists(urdf_source))
                {
                    std::cout << "[dyros_robot_controller] URDF file loaded successfully!: " << urdf_source << std::endl;
                }
                else
                {
                    std::cerr << "\033[31m" << "[dyros_robot_controller] URDF file does not exist! : " << "\033[0m" << urdf_source << "\033[0m" << std::endl;
                    std::exit(EXIT_FAILURE);
                }

                pinocchio::urdf::buildModel(urdf_source, pin().model, /*verbose=*/false);
            }

            pin().data = pinocchio::Data(pin().model);

            if (use_xml)
            {
                std::istringstream urdf_stream(urdf_source);
                if (std::filesystem::exists(packages_path) && std::filesystem::is_directory(packages_path))
                {
                    std::cout << "[dyros_robot_controller] Package folder loaded successfully!: " << packages_path << std::endl;
                    pinocchio::urdf::buildGeom(pin().model, urdf_stream, pinocchio::COLLISION, pin().geom_model, packages_path);
                }
                else
                {
                    std::clog << "\033[33m" << "[dyros_robot_controller] Packages folder does not exist! : " << "\033[0m" << packages_path << "\033[0m" << std::endl;
                    std::clog << "\033[33m" << "[dyros_robot_controller] Collision model for the robot may not be perfect!" << "\033[0m" << std::endl;
                    pinocchio::urdf::buildGeom(pin().model, urdf_stream, pinocchio::COLLISION, pin().geom_model);
                }
            }
            else
            {
                if (std::filesystem::exists(packages_path) && std::filesystem::is_directory(packages_path))
                {
                    std::cout << "[dyros_robot_controller] Package folder loaded successfully!: " << packages_path << std::endl;
                    pinocchio::urdf::buildGeom(pin().model, urdf_source, pinocchio::COLLISION, pin().geom_model, packages_path);
                }
                else
                {
                    std::clog << "\033[33m" << "[dyros_robot_controller] Packages folder does not exist! : " << "\033[0m" << packages_path << "\033[0m" << std::endl;
                    std::clog << "\033[33m" << "[dyros_robot_controller] Collision model for the robot may not be perfect!" << "\033[0m" << std::endl;
                    pinocchio::urdf::buildGeom(pin().model, urdf_source, pinocchio::COLLISION, pin().geom_model);
                }
            }

            pin().geom_model.addAllCollisionPairs();

            if (use_xml)
            {
                if (!srdf_source.empty())
                {
                    std::cout << "[dyros_robot_controller] SRDF XML loaded successfully!" << std::endl;
                    pinocchio::srdf::removeCollisionPairsFromXML(pin().model, pin().geom_model, srdf_source, false/*verbose*/);
                }
                else
                {
                    std::clog << "\033[33m" << "[dyros_robot_controller] SRDF XML is empty!" << "\033[0m" << std::endl;
                    std::clog << "\033[33m" << "[dyros_robot_controller] All the collision pairs is activated!" << "\033[0m" << std::endl;
                }
            }
            else
            {
                if (std::filesystem::exists(srdf_source))
                {
                    std::cout << "[dyros_robot_controller] SRDF file loaded successfully!: " << srdf_source << std::endl;
                    pinocchio::srdf::removeCollisionPairs(pin().model, pin().geom_model, srdf_source);
                }
                else
                {
                    std::clog << "\033[33m" << "[dyros_robot_controller] SRDF file does not exist! : " << "\033[0m" << srdf_source << "\033[0m" << std::endl;
                    std::clog << "\033[33m" << "[dyros_robot_controller] All the collision pairs is activated!" << "\033[0m" << std::endl;
                }
            }

            pin().geom_data = pinocchio::GeometryData(pin().geom_model);

            // Populate aabb_center / aabb_radius for each geometry object so that
            // the broadphase bounding-sphere filter in getMinDistance() works correctly.
            for (auto &go : pin().geom_model.geometryObjects)
                go.geometry->computeLocalAABB();

            dof_ = pin().model.joints.size() - 1; // except world joint

            // Initialize joint space state
            q_.setZero(dof_);
            qdot_.setZero(dof_);

            // Set joint state limit
            q_lb_ = pin().model.lowerPositionLimit;
            q_ub_ = pin().model.upperPositionLimit;
            qdot_lb_ = -pin().model.velocityLimit;
            qdot_ub_ = pin().model.velocityLimit;
            qddot_lb_ = pin().model.lowerAccelerationLimit;
            qddot_ub_ = pin().model.upperAccelerationLimit;
            jerk_lb_ = pin().model.lowerJerkLimit;
            jerk_ub_ = pin().model.upperJerkLimit;
            torque_lb_ = -pin().model.effortLimit;
            torque_ub_ = pin().model.effortLimit;

            // Initialize joint space dynamics
            M_.setZero(dof_,dof_);
            M_inv_.setZero(dof_,dof_);
            g_.setZero(dof_);
            c_.setZero(dof_);
            NLE_.setZero(dof_);

            link_frame_names_.clear();
            joint_frame_names_.clear();
            joint_names_.clear();
            link_frame_set_.clear();
            joint_frame_set_.clear();
            root_link_name_.clear();

            // Populate pinocchio joint names (skip universe at index 0)
            joint_names_.reserve(pin().model.njoints > 0 ? pin().model.njoints - 1 : 0);
            for (pinocchio::JointIndex jid = 1; jid < (pinocchio::JointIndex)pin().model.njoints; ++jid)
                joint_names_.push_back(pin().model.names[jid]);

            // Collect frames
            for (pinocchio::FrameIndex i = 0; i < pin().model.frames.size(); ++i)
            {
                const auto& f = pin().model.frames[i];

                // LINK frames (URDF <link>)
                if (f.type == pinocchio::FrameType::BODY && f.name != "universe")
                {
                    link_frame_names_.push_back(f.name);
                    link_frame_set_.insert(f.name);

                    // Root link: BODY directly attached to universe joint
                    if (f.parentJoint == 0 && root_link_name_.empty())
                        root_link_name_ = f.name;
                }

                // JOINT frames (URDF <joint>)
                else if (f.type == pinocchio::FrameType::JOINT)
                {
                    joint_frame_names_.push_back(f.name);
                    joint_frame_set_.insert(f.name);
                }
            }

            if (link_frame_names_.empty()) throw std::runtime_error("RobotData: no BODY frames found in model.");

            // Fallback root link
            if (root_link_name_.empty()) root_link_name_ = link_frame_names_.front();
        }

        std::string RobotData::getVerbose() const
        {
            std::ostringstream oss;
            oss << "Total nq = " << pin().model.nq << '\n'
                << "Total nv = " << pin().model.nv << "\n\n";
            oss << " id | name                 | nq | nv | idx_q | idx_v\n";
            oss << "----+----------------------+----+----+-------+------\n";
            for (pinocchio::JointIndex id = 1; id < pin().model.joints.size(); ++id)
            {
                oss << std::setw(3)  << id << " | "
                    << std::setw(20) << pin().model.names[id] << " | "
                    << std::setw(2)  << pin().model.nqs[id]   << " | "
                    << std::setw(2)  << pin().model.nvs[id]   << " | "
                    << std::setw(5)  << pin().model.idx_qs[id]<< " | "
                    << std::setw(4)  << pin().model.idx_vs[id]<< '\n';
            }
            return oss.str();
        }

        bool RobotData::updateState(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot)
        {
            q_ = q;
            qdot_ = qdot;
        
            if(!updateKinematics(q_, qdot_)) return false;
            if(!updateDynamics(q_, qdot_)) return false;
            return true;
        }

        bool RobotData::updateKinematics(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot)
        {
            pinocchio::forwardKinematics(pin().model, pin().data, q, qdot);
            pinocchio::updateFramePlacements(pin().model, pin().data);
            pinocchio::computeJointJacobians(pin().model, pin().data, q);
            pinocchio::computeJointJacobiansTimeVariation(pin().model, pin().data, q, qdot);
        
            return true;
        }
        
        bool RobotData::updateDynamics(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot)
        {
            pinocchio::crba(pin().model, pin().data, q);
            pinocchio::computeGeneralizedGravity(pin().model, pin().data, q);
            pinocchio::nonLinearEffects(pin().model, pin().data, q, qdot);
        
            // update joint space dynamics
            M_ = pin().data.M;
            M_ = M_.selfadjointView<Upper>();  // Only upper triangular part of M_ is computed by pinocchio::crba
            M_inv_ = DyrosMath::PinvCOD(M_);
            g_ = pin().data.g;
            NLE_ = pin().data.nle;
            c_ = NLE_ - g_;
        
            return true;
        }

        // ================================ Compute Functions ================================
        // Joint space  
        MatrixXd RobotData::computeMassMatrix(const Eigen::Ref<const VectorXd>& q)
        {      
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::crba(pin().model, data, q);
            data.M = data.M.selfadjointView<Upper>();  // Only upper triangular part of M_ is computed by pinocchio::crba
        
            return data.M;
        }
        
        VectorXd RobotData::computeGravity(const Eigen::Ref<const VectorXd>& q)
        {      
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::computeGeneralizedGravity(pin().model, data, q);
            
            return data.g;
        }
        
        VectorXd RobotData::computeCoriolis(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot)
        { 
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::computeCoriolisMatrix(pin().model, data, q, qdot);
        
            return data.C * qdot;
        }
        
        VectorXd RobotData::computeNonlinearEffects(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot)
        {
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::nonLinearEffects(pin().model, data, q, qdot);
        
            return data.nle;
        }
        
        // Task space
        Affine3d RobotData::computePose(const Eigen::Ref<const VectorXd>& q, const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return Affine3d::Identity();
            }
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::framesForwardKinematics(pin().model, data, q);
            Affine3d link_pose;
            link_pose.matrix() = data.oMf[link_index].toHomogeneousMatrix();
        
            return link_pose;
        }
        
        MatrixXd RobotData::computeJacobian(const Eigen::Ref<const VectorXd>& q, const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return MatrixXd::Zero(6,dof_);
            }
            MatrixXd J;
            J.setZero(6,dof_);
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::computeJointJacobians(pin().model, data, q);
            pinocchio::computeFrameJacobian(pin().model, data, q, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, J);
        
            return J;
        }
        
        MatrixXd RobotData::computeJacobianTimeVariation(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return MatrixXd::Zero(6,dof_);
            }
            MatrixXd Jdot;
            Jdot.setZero(6,dof_);
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);
            pinocchio::getFrameJacobianTimeVariation(pin().model, data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jdot);
        
            return Jdot;
        }
        
        VectorXd RobotData::computeVelocity(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const std::string& link_name)
        {
            MatrixXd J = computeJacobian(q, link_name);
            
            return J * qdot;
        }
        
        MinDistResult RobotData::computeMinDistance(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const bool verbose)
        {
            MinDistResult result;
            result.setZero(q.size());
        
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::GeometryData geom_data = pinocchio::GeometryData(pin().geom_model);

            pinocchio::updateGeometryPlacements(pin().model, data, pin().geom_model, geom_data, q);

            constexpr double broadphase_margin = 0.3;  // [m]

            double minDistance = std::numeric_limits<double>::max();
            int    minPairIdx  = -1;

            for (std::size_t idx = 0; idx < pin().geom_model.collisionPairs.size(); ++idx)
            {
                const auto &pair = pin().geom_model.collisionPairs[idx];
                const auto &gA   = pin().geom_model.geometryObjects[pair.first];
                const auto &gB   = pin().geom_model.geometryObjects[pair.second];

                const double rA = static_cast<double>(gA.geometry->aabb_radius);
                const double rB = static_cast<double>(gB.geometry->aabb_radius);
                const bool aabb_valid = (rA > 0.0) && (rB > 0.0);

                double pairDist;
                if (aabb_valid)
                {
                    const Vector3d posA = geom_data.oMg[pair.first].act(
                        gA.geometry->aabb_center.cast<double>());
                    const Vector3d posB = geom_data.oMg[pair.second].act(
                        gB.geometry->aabb_center.cast<double>());
                    const double approx_dist = (posA - posB).norm() - rA - rB;

                    if (approx_dist > broadphase_margin)
                    {
                        geom_data.distanceResults[idx].min_distance = approx_dist;
                        pairDist = approx_dist;
                    }
                    else
                    {
                        pinocchio::computeDistance(pin().geom_model, geom_data, idx);
                        pairDist = geom_data.distanceResults[idx].min_distance;
                    }
                }
                else
                {
                    pinocchio::computeDistance(pin().geom_model, geom_data, idx);
                    pairDist = geom_data.distanceResults[idx].min_distance;
                }

                if (pairDist < minDistance)
                {
                    minDistance = pairDist;
                    minPairIdx  = static_cast<int>(idx);
                }
            }
            result.distance = minDistance;
        
            if (minPairIdx >= 0 && verbose)
            {
                const auto &pair   = pin().geom_model.collisionPairs[minPairIdx];
                const std::string &link1 =
                    pin().geom_model.geometryObjects[pair.first].name;
                const std::string &link2 =
                    pin().geom_model.geometryObjects[pair.second].name;
        
                std::cout << "[RobotDataBase] Closest links: " << link1
                        << "  <->  " << link2
                        << "   |  distance = " << minDistance << " [m]\n";
            }
        
            if(with_grad || with_graddot)
            {
                pinocchio::computeJointJacobians(pin().model, data, q);
                const auto &pair  = pin().geom_model.collisionPairs[minPairIdx];
                const int geomA = pair.first,  geomB = pair.second;
                const int jointA = pin().geom_model.geometryObjects[geomA].parentJoint;
                const int jointB = pin().geom_model.geometryObjects[geomB].parentJoint;
        
                // Witness points & normal (world frame)
                const auto &res = geom_data.distanceResults[minPairIdx];
                const Vector3d pA = res.nearest_points[0];
                const Vector3d pB = res.nearest_points[1];
                const Vector3d pB_minus_pA = pB - pA;
                const double witness_dist = pB_minus_pA.norm();
                if (!std::isfinite(witness_dist) || witness_dist <= 1e-12)
                {
                    return result;
                }
                const Vector3d n  = pB_minus_pA / witness_dist;
        
                // Joint-space 6 × total_dof Jacobians for the two parent joints
                MatrixXd J_jointA = MatrixXd::Zero(6, q.size());
                MatrixXd J_jointB = MatrixXd::Zero(6, q.size());
                pinocchio::getJointJacobian(pin().model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                pinocchio::getJointJacobian(pin().model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);
        
                // r = point - joint-origin (world)
                const Vector3d rA = pA - data.oMi[jointA].translation();
                const Vector3d rB = pB - data.oMi[jointB].translation();
        
                // Linear part of point Jacobian: Jp = Jv + ω×r
                auto skew = [](const Vector3d &v)->Matrix3d{
                            return (Matrix3d() <<   0, -v.z(),  v.y(),
                                                v.z(),      0, -v.x(),
                                            -v.y(),  v.x(),     0).finished(); };
        
                const MatrixXd JA = J_jointA.topRows<3>() - skew(rA) * J_jointA.bottomRows<3>();
                const MatrixXd JB = J_jointB.topRows<3>() - skew(rB) * J_jointB.bottomRows<3>();
        
                // d/dq (‖pB - pA‖) = nᵀ (J_B - J_A)
                result.grad =( n.transpose() * (JB - JA)).transpose();   // total_dof × 1
                if(minDistance < 0) result.grad *= -1.;
        
                if(with_graddot)
                {
                    pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);
        
                    MatrixXd J_jointA_dot = MatrixXd::Zero(6, q.size());
                    MatrixXd J_jointB_dot = MatrixXd::Zero(6, q.size());
                    pinocchio::getJointJacobianTimeVariation(pin().model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                    pinocchio::getJointJacobianTimeVariation(pin().model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);
        
                    const Vector3d pA_dot = JA * qdot;
                    const Vector3d pB_dot = JB * qdot;
        
                    const Vector3d rA_dot = pA_dot - J_jointA.topRows<3>() * qdot;
                    const Vector3d rB_dot = pB_dot - J_jointB.topRows<3>() * qdot;
        
                    const MatrixXd JA_dot = J_jointA_dot.topRows<3>() - (skew(rA_dot) * J_jointA.bottomRows<3>() + skew(rA) * J_jointA_dot.bottomRows<3>());
                    const MatrixXd JB_dot = J_jointB_dot.topRows<3>() - (skew(rB_dot) * J_jointB.bottomRows<3>() + skew(rB) * J_jointB_dot.bottomRows<3>());
        
                    result.grad_dot = (n.transpose() * (JB_dot - JA_dot)).transpose(); // neglect n_dot term
                }
            }
        
            return result;  
        }
        
        AllPairDistResult RobotData::computeAllPairDistances(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const bool is_per_link)
        {
            AllPairDistResult result;
            const std::size_t nPairs = pin().geom_model.collisionPairs.size();
            result.results.resize(nPairs);

            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::GeometryData geom_data = pinocchio::GeometryData(pin().geom_model);
            pinocchio::updateGeometryPlacements(pin().model, data, pin().geom_model, geom_data, q);
            if (with_grad || with_graddot) pinocchio::computeJointJacobians(pin().model, data, q);
            if (with_graddot) pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);

            auto skew = [](const Vector3d &v)->Matrix3d{
                        return (Matrix3d() <<     0, -v.z(),  v.y(),
                                              v.z(),      0, -v.x(),
                                             -v.y(),  v.x(),     0).finished(); };

            for (std::size_t idx = 0; idx < nPairs; ++idx)
            {
                PairDistResult& pr = result.results[idx];
                pr.setZero(static_cast<int>(q.size()));
                pr.pair_index = static_cast<int>(idx);

                const auto &pair = pin().geom_model.collisionPairs[idx];
                const auto &gA   = pin().geom_model.geometryObjects[pair.first];
                const auto &gB   = pin().geom_model.geometryObjects[pair.second];
                pr.link1 = gA.name;
                pr.link2 = gB.name;
                pr.link1_id = static_cast<int>(gA.parentJoint);
                pr.link2_id = static_cast<int>(gB.parentJoint);

                pinocchio::computeDistance(pin().geom_model, geom_data, idx);
                const double pairDist = geom_data.distanceResults[idx].min_distance;
                pr.distance = pairDist;

                // Gradient for every pair when requested.
                if (with_grad || with_graddot)
                {
                    const int geomA = pair.first,  geomB = pair.second;
                    const int jointA = pin().geom_model.geometryObjects[geomA].parentJoint;
                    const int jointB = pin().geom_model.geometryObjects[geomB].parentJoint;

                    const auto &res = geom_data.distanceResults[idx];
                    const Vector3d pA = res.nearest_points[0];
                    const Vector3d pB = res.nearest_points[1];
                    const Vector3d pB_minus_pA = pB - pA;
                    const double witness_dist = pB_minus_pA.norm();
                    if (!std::isfinite(witness_dist) || witness_dist <= 1e-12) continue; // leave zero gradient
                    const Vector3d n = pB_minus_pA / witness_dist;

                    MatrixXd J_jointA = MatrixXd::Zero(6, q.size());
                    MatrixXd J_jointB = MatrixXd::Zero(6, q.size());
                    pinocchio::getJointJacobian(pin().model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                    pinocchio::getJointJacobian(pin().model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);

                    const Vector3d rAo = pA - data.oMi[jointA].translation();
                    const Vector3d rBo = pB - data.oMi[jointB].translation();

                    const MatrixXd JA = J_jointA.topRows<3>() - skew(rAo) * J_jointA.bottomRows<3>();
                    const MatrixXd JB = J_jointB.topRows<3>() - skew(rBo) * J_jointB.bottomRows<3>();

                    pr.grad = (n.transpose() * (JB - JA)).transpose();
                    if (pairDist < 0) pr.grad *= -1.0;

                    if (with_graddot)
                    {
                        MatrixXd J_jointA_dot = MatrixXd::Zero(6, q.size());
                        MatrixXd J_jointB_dot = MatrixXd::Zero(6, q.size());
                        pinocchio::getJointJacobianTimeVariation(pin().model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                        pinocchio::getJointJacobianTimeVariation(pin().model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);

                        const Vector3d pA_dot = JA * qdot;
                        const Vector3d pB_dot = JB * qdot;
                        const Vector3d rA_dot = pA_dot - J_jointA.topRows<3>() * qdot;
                        const Vector3d rB_dot = pB_dot - J_jointB.topRows<3>() * qdot;

                        const MatrixXd JA_dot = J_jointA_dot.topRows<3>() - (skew(rA_dot) * J_jointA.bottomRows<3>() + skew(rAo) * J_jointA_dot.bottomRows<3>());
                        const MatrixXd JB_dot = J_jointB_dot.topRows<3>() - (skew(rB_dot) * J_jointB.bottomRows<3>() + skew(rBo) * J_jointB_dot.bottomRows<3>());

                        pr.grad_dot = (n.transpose() * (JB_dot - JA_dot)).transpose();
                    }
                }
            }

            if (is_per_link)
            {
                std::map<std::pair<int, int>, PairDistResult> closest_by_link;
                for (const PairDistResult& primitive : result.results)
                {
                    int first = primitive.link1_id;
                    int second = primitive.link2_id;
                    if (first > second) std::swap(first, second);
                    const auto key = std::make_pair(first, second);
                    const auto found = closest_by_link.find(key);
                    if (found == closest_by_link.end() || primitive.distance < found->second.distance)
                    {
                        closest_by_link[key] = primitive;
                    }
                }

                result.results.clear();
                result.results.reserve(closest_by_link.size());
                for (const auto& item : closest_by_link)
                    result.results.push_back(item.second);
            }

            // min_index/min_distance must be computed against the final results
            // array: is_per_link may have reduced and reordered it above, so an
            // index recorded during the primitive-pair loop would no longer
            // line up with result.results.
            result.min_index = -1;
            result.min_distance = std::numeric_limits<double>::max();
            for (std::size_t i = 0; i < result.results.size(); ++i)
            {
                if (result.results[i].distance < result.min_distance)
                {
                    result.min_distance = result.results[i].distance;
                    result.min_index = static_cast<int>(i);
                }
            }

            return result;
        }

        ManipulabilityResult RobotData::computeManipulability(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const std::string& link_name)
        {
            ManipulabilityResult result;
            result.setZero(q.size());
        
            MatrixXd J = computeJacobian(q, link_name);
            result.manipulability = sqrt((J*J.transpose()).determinant());
        
            if(with_grad || with_graddot)
            {
                pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
                if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
                {
                    std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                    return result;
                }
                
                MatrixXd JJt = J*J.transpose();
                MatrixXd JJt_inv = DyrosMath::PinvCOD(JJt);
                std::vector<MatrixXd> dJ_dq;
                dJ_dq.resize(dof_);
                pinocchio::Data data = pinocchio::Data(pin().model);
                
                for(size_t i=0; i<dof_; ++i)
                {
                    VectorXd qdot_i = VectorXd::Zero(dof_);
                    qdot_i[i] = 1.0;
                    pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot_i);
                    dJ_dq[i].setZero(6,dof_);
                    pinocchio::getFrameJacobianTimeVariation(pin().model, data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJ_dq[i]);
        
                    result.grad(i) = result.manipulability * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                }
        
                if(with_graddot)
                {
                    pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);
                    MatrixXd Jdot;
                    pinocchio::getFrameJacobianTimeVariation(pin().model, data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jdot);
                    double mani_dot = result.manipulability * (Jdot * J.transpose() * JJt_inv).trace();
        
                    MatrixXd JJt_dot = 2 * Jdot* J.transpose();
                    MatrixXd JJt_inv_dot = -(JJt_inv * JJt_dot * JJt_inv);
        
                    for(size_t i=0; i<dof_; ++i)
                    {
                        result.grad_dot[i] = mani_dot * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                        result.grad_dot[i] += result.manipulability * (dJ_dq[i] * Jdot.transpose() * JJt_inv + 
                                            dJ_dq[i] * J.transpose() * JJt_inv_dot).trace(); // negelect dJ_dq_dot term
                    }
                }
            }
        
            return result;
        }

        // ================================ Get Functions ================================
        bool RobotData::hasLinkFrame(const std::string& name) const
        {
            return link_frame_set_.count(name) > 0;
        }

        bool RobotData::hasJointFrame(const std::string& name) const
        {
            return joint_frame_set_.count(name) > 0;
        }

        const std::vector<std::string>& RobotData::getJointNames() const
        {
            return joint_names_;
        }

        int RobotData::getJointQIndex(const std::string& name)
        {
            pinocchio::JointIndex joint_id = pin().model.getJointId(name);
            if (joint_id == 0) return -1;
            return static_cast<int>(pin().model.joints[joint_id].idx_q());
        }

        int RobotData::getJointVIndex(const std::string& name)
        {
            pinocchio::JointIndex joint_id = pin().model.getJointId(name);
            if (joint_id == 0) return -1;
            return static_cast<int>(pin().model.joints[joint_id].idx_v());
        }

        // Task space  
        Affine3d RobotData::getPose(const std::string& link_name) const
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return Affine3d::Identity();
            }
            Affine3d link_pose;
            link_pose.matrix() = pin().data.oMf[link_index].toHomogeneousMatrix();
        
            return link_pose;
        }
        
        MatrixXd RobotData::getJacobian(const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return MatrixXd::Zero(6,dof_);
            }
        
            return pinocchio::getFrameJacobian(pin().model, pin().data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);
        }
        
        MatrixXd RobotData::getJacobianTimeVariation(const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return MatrixXd::Zero(6,dof_);
            }
            MatrixXd Jdot;
            Jdot.setZero(6,dof_);
            pinocchio::getFrameJacobianTimeVariation(pin().model, pin().data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jdot);
        
            return Jdot;
        }
        
        VectorXd RobotData::getVelocity(const std::string& link_name)
        {
            return getJacobian(link_name) * qdot_;
        }

        int RobotData::getNumCollisionPairs() const
        {
            return static_cast<int>(pin().geom_model.collisionPairs.size());
        }

        MinDistResult RobotData::getMinDistance(const bool& with_grad, const bool& with_graddot, const bool verbose)
        {
            MinDistResult result;
            result.setZero(q_.size());
        
            pinocchio::updateGeometryPlacements(pin().model, pin().data, pin().geom_model, pin().geom_data, q_);

            // Broadphase filter: skip FCL distance query for pairs whose bounding spheres
            // are more than broadphase_margin apart — set approximate distance instead.
            constexpr double broadphase_margin = 0.3;  // [m]

            double minDistance = std::numeric_limits<double>::max();
            int    minPairIdx  = -1;

            for (std::size_t idx = 0; idx < pin().geom_model.collisionPairs.size(); ++idx)
            {
                const auto &pair = pin().geom_model.collisionPairs[idx];
                const auto &gA   = pin().geom_model.geometryObjects[pair.first];
                const auto &gB   = pin().geom_model.geometryObjects[pair.second];

                // Bounding-sphere broadphase check (world-frame centre = oMg * aabb_center)
                // aabb_radius defaults to -1 when not computed — guard against that.
                const double rA = static_cast<double>(gA.geometry->aabb_radius);
                const double rB = static_cast<double>(gB.geometry->aabb_radius);
                const bool aabb_valid = (rA > 0.0) && (rB > 0.0);

                double pairDist;
                if (aabb_valid)
                {
                    const Vector3d posA = pin().geom_data.oMg[pair.first].act(gA.geometry->aabb_center.cast<double>());
                    const Vector3d posB = pin().geom_data.oMg[pair.second].act(gB.geometry->aabb_center.cast<double>());
                    const double approx_dist = (posA - posB).norm() - rA - rB;

                    if (approx_dist > broadphase_margin)
                    {
                        // Far pair: skip full FCL query, use conservative estimate
                        pin().geom_data.distanceResults[idx].min_distance = approx_dist;
                        pairDist = approx_dist;
                    }
                    else
                    {
                        pinocchio::computeDistance(pin().geom_model, pin().geom_data, idx);
                        pairDist = pin().geom_data.distanceResults[idx].min_distance;
                    }
                }
                else
                {
                    // aabb not initialised — always run full FCL query
                    pinocchio::computeDistance(pin().geom_model, pin().geom_data, idx);
                    pairDist = pin().geom_data.distanceResults[idx].min_distance;
                }

                if (pairDist < minDistance)
                {
                    minDistance = pairDist;
                    minPairIdx  = static_cast<int>(idx);
                }
            }
            result.distance = minDistance;
        
            if (minPairIdx >= 0 && verbose)
            {
                const auto &pair   = pin().geom_model.collisionPairs[minPairIdx];
                const std::string &link1 =
                    pin().geom_model.geometryObjects[pair.first].name;
                const std::string &link2 =
                    pin().geom_model.geometryObjects[pair.second].name;
        
                std::cout << "[RobotDataBase] Closest links: " << link1
                        << "  <->  " << link2
                        << "   |  distance = " << minDistance << " [m]\n";
            }

            if(minPairIdx < 0)
            {
                return result;
            }
        
            if(with_grad || with_graddot)
            {
                const auto &pair  = pin().geom_model.collisionPairs[minPairIdx];
                const int   geomA = pair.first,  geomB = pair.second;
                const int   jointA = pin().geom_model.geometryObjects[geomA].parentJoint;
                const int   jointB = pin().geom_model.geometryObjects[geomB].parentJoint;
        
                // Witness points & normal (world frame)
                const auto &res = pin().geom_data.distanceResults[minPairIdx];
                const Vector3d pA = res.nearest_points[0];
                const Vector3d pB = res.nearest_points[1];
                const Vector3d pB_minus_pA = pB - pA;
                const double witness_dist = pB_minus_pA.norm();
                if (!std::isfinite(witness_dist) || witness_dist <= 1e-12)
                {
                    return result;
                }
                const Vector3d n  = pB_minus_pA / witness_dist;
        
                // Joint-space 6 × total_dof Jacobians for the two parent joints
                MatrixXd J_jointA = MatrixXd::Zero(6, q_.size());
                MatrixXd J_jointB = MatrixXd::Zero(6, q_.size());
                pinocchio::getJointJacobian(pin().model, pin().data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                pinocchio::getJointJacobian(pin().model, pin().data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);
        
                // r = point - joint-origin (world)
                const Vector3d rA = pA - pin().data.oMi[jointA].translation();
                const Vector3d rB = pB - pin().data.oMi[jointB].translation();
        
                // Linear part of point Jacobian: Jp = Jv + ω×r
                auto skew = [](const Vector3d &v)->Matrix3d{
                            return (Matrix3d() <<   0, -v.z(),  v.y(),
                                                v.z(),      0, -v.x(),
                                            -v.y(),  v.x(),     0).finished(); };
        
                const MatrixXd JA = J_jointA.topRows<3>() - skew(rA) * J_jointA.bottomRows<3>();
                const MatrixXd JB = J_jointB.topRows<3>() - skew(rB) * J_jointB.bottomRows<3>();
        
                // d/dq (‖pB - pA‖) = nᵀ (J_B - J_A)
                result.grad =( n.transpose() * (JB - JA)).transpose();   // total_dof × 1
                if(minDistance < 0) result.grad *= -1.;
        
                if(with_graddot)
                {
                    MatrixXd J_jointA_dot = MatrixXd::Zero(6, q_.size());
                    MatrixXd J_jointB_dot = MatrixXd::Zero(6, q_.size());
                    pinocchio::getJointJacobianTimeVariation(pin().model, pin().data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                    pinocchio::getJointJacobianTimeVariation(pin().model, pin().data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);
        
                    const Vector3d pA_dot = JA * qdot_;
                    const Vector3d pB_dot = JB * qdot_;
        
                    const Vector3d rA_dot = pA_dot - J_jointA.topRows<3>() * qdot_;
                    const Vector3d rB_dot = pB_dot - J_jointB.topRows<3>() * qdot_;
        
                    const MatrixXd JA_dot = J_jointA_dot.topRows<3>() - (skew(rA_dot) * J_jointA.bottomRows<3>() + skew(rA) * J_jointA_dot.bottomRows<3>());
                    const MatrixXd JB_dot = J_jointB_dot.topRows<3>() - (skew(rB_dot) * J_jointB.bottomRows<3>() + skew(rB) * J_jointB_dot.bottomRows<3>());
        
                    result.grad_dot = (n.transpose() * (JB_dot - JA_dot)).transpose(); // neglect n_dot term
                }
            }
        
            return result;     
        }
    
        AllPairDistResult RobotData::getAllPairDistances(const bool& with_grad, const bool& with_graddot, const bool is_per_link)
        {
            AllPairDistResult result;
            const std::size_t nPairs = pin().geom_model.collisionPairs.size();
            result.results.resize(nPairs);

            pinocchio::updateGeometryPlacements(pin().model, pin().data, pin().geom_model, pin().geom_data, q_);

            auto skew = [](const Vector3d &v)->Matrix3d{
                        return (Matrix3d() <<     0, -v.z(),  v.y(),
                                              v.z(),      0, -v.x(),
                                             -v.y(),  v.x(),     0).finished(); };

            for (std::size_t idx = 0; idx < nPairs; ++idx)
            {
                PairDistResult& pr = result.results[idx];
                pr.setZero(static_cast<int>(q_.size()));
                pr.pair_index = static_cast<int>(idx);

                const auto &pair = pin().geom_model.collisionPairs[idx];
                const auto &gA   = pin().geom_model.geometryObjects[pair.first];
                const auto &gB   = pin().geom_model.geometryObjects[pair.second];
                pr.link1 = gA.name;
                pr.link2 = gB.name;
                pr.link1_id = static_cast<int>(gA.parentJoint);
                pr.link2_id = static_cast<int>(gB.parentJoint);

                pinocchio::computeDistance(pin().geom_model, pin().geom_data, idx);
                const double pairDist = pin().geom_data.distanceResults[idx].min_distance;
                pr.distance = pairDist;

                // Gradient for every pair when requested.
                if (with_grad || with_graddot)
                {
                    const int geomA = pair.first,  geomB = pair.second;
                    const int jointA = pin().geom_model.geometryObjects[geomA].parentJoint;
                    const int jointB = pin().geom_model.geometryObjects[geomB].parentJoint;

                    const auto &res = pin().geom_data.distanceResults[idx];
                    const Vector3d pA = res.nearest_points[0];
                    const Vector3d pB = res.nearest_points[1];
                    const Vector3d pB_minus_pA = pB - pA;
                    const double witness_dist = pB_minus_pA.norm();
                    if (!std::isfinite(witness_dist) || witness_dist <= 1e-12) continue; // leave zero gradient
                    const Vector3d n = pB_minus_pA / witness_dist;

                    MatrixXd J_jointA = MatrixXd::Zero(6, q_.size());
                    MatrixXd J_jointB = MatrixXd::Zero(6, q_.size());
                    pinocchio::getJointJacobian(pin().model, pin().data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                    pinocchio::getJointJacobian(pin().model, pin().data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);

                    const Vector3d rAo = pA - pin().data.oMi[jointA].translation();
                    const Vector3d rBo = pB - pin().data.oMi[jointB].translation();

                    const MatrixXd JA = J_jointA.topRows<3>() - skew(rAo) * J_jointA.bottomRows<3>();
                    const MatrixXd JB = J_jointB.topRows<3>() - skew(rBo) * J_jointB.bottomRows<3>();

                    pr.grad = (n.transpose() * (JB - JA)).transpose();
                    if (pairDist < 0) pr.grad *= -1.0;

                    if (with_graddot)
                    {
                        MatrixXd J_jointA_dot = MatrixXd::Zero(6, q_.size());
                        MatrixXd J_jointB_dot = MatrixXd::Zero(6, q_.size());
                        pinocchio::getJointJacobianTimeVariation(pin().model, pin().data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                        pinocchio::getJointJacobianTimeVariation(pin().model, pin().data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);

                        const Vector3d pA_dot = JA * qdot_;
                        const Vector3d pB_dot = JB * qdot_;
                        const Vector3d rA_dot = pA_dot - J_jointA.topRows<3>() * qdot_;
                        const Vector3d rB_dot = pB_dot - J_jointB.topRows<3>() * qdot_;

                        const MatrixXd JA_dot = J_jointA_dot.topRows<3>() - (skew(rA_dot) * J_jointA.bottomRows<3>() + skew(rAo) * J_jointA_dot.bottomRows<3>());
                        const MatrixXd JB_dot = J_jointB_dot.topRows<3>() - (skew(rB_dot) * J_jointB.bottomRows<3>() + skew(rBo) * J_jointB_dot.bottomRows<3>());

                        pr.grad_dot = (n.transpose() * (JB_dot - JA_dot)).transpose();
                    }
                }
            }

            if (is_per_link)
            {
                std::map<std::pair<int, int>, PairDistResult> closest_by_link;
                for (const PairDistResult& primitive : result.results)
                {
                    int first = primitive.link1_id;
                    int second = primitive.link2_id;
                    if (first > second) std::swap(first, second);
                    const auto key = std::make_pair(first, second);
                    const auto found = closest_by_link.find(key);
                    if (found == closest_by_link.end() || primitive.distance < found->second.distance)
                    {
                        closest_by_link[key] = primitive;
                    }
                }

                result.results.clear();
                result.results.reserve(closest_by_link.size());
                for (const auto& item : closest_by_link)
                    result.results.push_back(item.second);
            }

            // min_index/min_distance must be computed against the final results
            // array: is_per_link may have reduced and reordered it above, so an
            // index recorded during the primitive-pair loop would no longer
            // line up with result.results.
            result.min_index = -1;
            result.min_distance = std::numeric_limits<double>::max();
            for (std::size_t i = 0; i < result.results.size(); ++i)
            {
                if (result.results[i].distance < result.min_distance)
                {
                    result.min_distance = result.results[i].distance;
                    result.min_index = static_cast<int>(i);
                }
            }

            return result;
        }

        ManipulabilityResult RobotData::getManipulability(const bool& with_grad, const bool& with_graddot, const std::string& link_name)
        {
            ManipulabilityResult result;
            result.setZero(dof_);
        
            MatrixXd J = getJacobian(link_name);
            MatrixXd JJt = J*J.transpose();
            result.manipulability = sqrt((JJt).determinant());
        
        
            if(with_grad || with_graddot)
            {
                pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
                if (link_index == static_cast<pinocchio::FrameIndex>(-1))  
                {
                    std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                    return result;
                }
        
                
                MatrixXd JJt_inv = DyrosMath::PinvCOD(JJt);
                std::vector<MatrixXd> dJ_dq;
                dJ_dq.resize(dof_);
                pinocchio::Data data = pinocchio::Data(pin().model);
                
                for(size_t i=0; i<dof_; ++i)
                {
                    VectorXd qdot_i = VectorXd::Zero(dof_);
                    qdot_i[i] = 1.0;
                    pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q_, qdot_i);
                    dJ_dq[i].setZero(6,dof_);
                    pinocchio::getFrameJacobianTimeVariation(pin().model, data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJ_dq[i]);
                    
                    result.grad(i) = result.manipulability * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                }
        
        
                if(with_graddot)
                {
                    MatrixXd Jdot = getJacobianTimeVariation(link_name);
                    double mani_dot = result.manipulability * (Jdot * J.transpose() * JJt_inv).trace();
        
                    MatrixXd JJt_dot = 2 * Jdot* J.transpose();
                    MatrixXd JJt_inv_dot = -(JJt_inv * JJt_dot * JJt_inv);
        
                    for(size_t i=0; i<dof_; ++i)
                    {
                        result.grad_dot[i] = mani_dot * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                        result.grad_dot[i] += result.manipulability * (dJ_dq[i] * Jdot.transpose() * JJt_inv + 
                                            dJ_dq[i] * J.transpose() * JJt_inv_dot).trace(); // negelect dJ_dq_dot term
                    }
                }
            }
            return result;
        }
    } // namespace Manipulator
} // namespace drc
