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
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace drc
{
    namespace Manipulator
    {
        // A cylinder with a sphere of the same radius centred on each end disc, all on one link, is one capsule.
        static void mergeCapsules(pinocchio::GeometryModel& geom_model)
        {
            constexpr double tol = 1e-6;  // [m]
            std::vector<std::string> merged_spheres;
            for (auto& cyl_obj : geom_model.geometryObjects)
            {
                const auto* cyl = dynamic_cast<const coal::Cylinder*>(cyl_obj.geometry.get());
                if (!cyl) continue;

                const Vector3d end[2] = {cyl_obj.placement.act(Vector3d(0, 0, -cyl->halfLength)),
                                         cyl_obj.placement.act(Vector3d(0, 0,  cyl->halfLength))};
                std::string found[2];
                for (const auto& sph_obj : geom_model.geometryObjects)
                {
                    const auto* sph = dynamic_cast<const coal::Sphere*>(sph_obj.geometry.get());
                    if (!sph || sph_obj.parentFrame != cyl_obj.parentFrame) continue;
                    if (std::abs(sph->radius - cyl->radius) > tol) continue;
                    if (std::find(merged_spheres.begin(), merged_spheres.end(), sph_obj.name) != merged_spheres.end()) continue;  // a sphere belongs to one capsule only
                    for (int i = 0; i < 2; ++i)
                        if (found[i].empty() && sph_obj.name != found[1 - i] && (sph_obj.placement.translation() - end[i]).norm() < tol) found[i] = sph_obj.name;
                }
                if (found[0].empty() || found[1].empty()) continue;

                cyl_obj.geometry = std::make_shared<coal::Capsule>(cyl->radius, 2.0 * cyl->halfLength);
                merged_spheres.insert(merged_spheres.end(), {found[0], found[1]});
            }
            for (const auto& name : merged_spheres) geom_model.removeGeometryObject(name);
        }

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
                    throw std::runtime_error("[dyros_robot_controller] URDF XML is empty!");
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
                    throw std::runtime_error("[dyros_robot_controller] URDF file does not exist! : " + urdf_source);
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

            mergeCapsules(pin().geom_model);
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
            joint_armature_.setZero(dof_);
            joint_damping_.setZero(dof_);
            joint_friction_.setZero(dof_);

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
            M_.diagonal() += joint_armature_;
            M_inv_ = DyrosMath::PinvCOD(M_);
            g_ = pin().data.g;
            NLE_ = pin().data.nle;
            c_ = NLE_ - g_;
            NLE_ += joint_damping_.cwiseProduct(qdot) + joint_friction_.cwiseProduct((qdot / JOINT_FRICTION_VELOCITY).array().tanh().matrix());
        
            return true;
        }

        // ================================ Compute Functions ================================
        // Joint space  
        MatrixXd RobotData::computeMassMatrix(const Eigen::Ref<const VectorXd>& q)
        {      
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::crba(pin().model, data, q);
            data.M = data.M.selfadjointView<Upper>();  // Only upper triangular part of M_ is computed by pinocchio::crba
            data.M.diagonal() += joint_armature_;
        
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
        
            return data.nle + joint_damping_.cwiseProduct(qdot) + joint_friction_.cwiseProduct((qdot / JOINT_FRICTION_VELOCITY).array().tanh().matrix());
        }
        
        // Task space
        Affine3d RobotData::computePose(const Eigen::Ref<const VectorXd>& q, const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (!pin().model.existFrame(link_name))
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
            if (!pin().model.existFrame(link_name))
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
            if (!pin().model.existFrame(link_name))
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
        
        // Shared by computeMinDistance and getMinDistance: the placements and Jacobians are taken from data and geom_data.
        static MinDistResult minDistance(const pinocchio::Model& model, const pinocchio::GeometryModel& geom_model,
                                         const pinocchio::Data& data, pinocchio::GeometryData& geom_data,
                                         const Eigen::Ref<const VectorXd>& qdot, const bool with_grad, const bool with_graddot, const bool verbose)
        {
            MinDistResult result;
            result.setZero(qdot.size());
        
            // Broadphase filter: skip FCL distance query for pairs whose bounding spheres
            // are more than broadphase_margin apart — set approximate distance instead.
            constexpr double broadphase_margin = 0.3;  // [m]

            double minDistance = std::numeric_limits<double>::max();
            int    minPairIdx  = -1;

            for (std::size_t idx = 0; idx < geom_model.collisionPairs.size(); ++idx)
            {
                const auto &pair = geom_model.collisionPairs[idx];
                const auto &gA   = geom_model.geometryObjects[pair.first];
                const auto &gB   = geom_model.geometryObjects[pair.second];

                // Bounding-sphere broadphase check (world-frame centre = oMg * aabb_center)
                // aabb_radius defaults to -1 when not computed — guard against that.
                const double rA = static_cast<double>(gA.geometry->aabb_radius);
                const double rB = static_cast<double>(gB.geometry->aabb_radius);
                const bool aabb_valid = (rA > 0.0) && (rB > 0.0);

                double pairDist;
                if (aabb_valid)
                {
                    const Vector3d posA = geom_data.oMg[pair.first].act(gA.geometry->aabb_center.cast<double>());
                    const Vector3d posB = geom_data.oMg[pair.second].act(gB.geometry->aabb_center.cast<double>());
                    const double approx_dist = (posA - posB).norm() - rA - rB;

                    if (approx_dist > broadphase_margin)
                    {
                        // Far pair: skip full FCL query, use conservative estimate
                        geom_data.distanceResults[idx].min_distance = approx_dist;
                        pairDist = approx_dist;
                    }
                    else
                    {
                        pinocchio::computeDistance(geom_model, geom_data, idx);
                        pairDist = geom_data.distanceResults[idx].min_distance;
                    }
                }
                else
                {
                    // aabb not initialised — always run full FCL query
                    pinocchio::computeDistance(geom_model, geom_data, idx);
                    pairDist = geom_data.distanceResults[idx].min_distance;
                }

                if (pairDist < minDistance)
                {
                    minDistance = pairDist;
                    minPairIdx  = static_cast<int>(idx);
                }
            }
            result.distance = minDistance;
            // the broadphase filter skipped the closest pair: its witness points are needed for the gradient
            if (minPairIdx >= 0 && minDistance > broadphase_margin && (with_grad || with_graddot)) pinocchio::computeDistance(geom_model, geom_data, minPairIdx);
        
            if (minPairIdx >= 0 && verbose)
            {
                const auto &pair   = geom_model.collisionPairs[minPairIdx];
                const std::string &link1 =
                    geom_model.geometryObjects[pair.first].name;
                const std::string &link2 =
                    geom_model.geometryObjects[pair.second].name;
        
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
                const auto &pair  = geom_model.collisionPairs[minPairIdx];
                const int   geomA = pair.first,  geomB = pair.second;
                const int   jointA = geom_model.geometryObjects[geomA].parentJoint;
                const int   jointB = geom_model.geometryObjects[geomB].parentJoint;
        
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
                MatrixXd J_jointA = MatrixXd::Zero(6, qdot.size());
                MatrixXd J_jointB = MatrixXd::Zero(6, qdot.size());
                pinocchio::getJointJacobian(model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                pinocchio::getJointJacobian(model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);
        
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
                    MatrixXd J_jointA_dot = MatrixXd::Zero(6, qdot.size());
                    MatrixXd J_jointB_dot = MatrixXd::Zero(6, qdot.size());
                    pinocchio::getJointJacobianTimeVariation(model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                    pinocchio::getJointJacobianTimeVariation(model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);
        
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

        MinDistResult RobotData::computeMinDistance(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const bool verbose)
        {
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::GeometryData geom_data = pinocchio::GeometryData(pin().geom_model);
            pinocchio::updateGeometryPlacements(pin().model, data, pin().geom_model, geom_data, q);
            if (with_grad || with_graddot) pinocchio::computeJointJacobians(pin().model, data, q);
            if (with_graddot) pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);
            return minDistance(pin().model, pin().geom_model, data, geom_data, qdot, with_grad, with_graddot, verbose);
        }

        // Vertices of a collision geometry for the separating plane with the unit normal vector n: the geometry is on one side of
        // the plane if the balls of the given radius around its vertices are. The vertices are fixed to the link.
        struct GeometryVertices
        {
            std::vector<Vector3d> points;      // in the world frame
            double radius = 0.0;
            Vector3d moment = Vector3d::Zero();     // d(radius)/dt = moment.dot(w), w the angular velocity of the link
            Vector3d moment_dot = Vector3d::Zero();
        };

        static GeometryVertices getGeometryVertices(const coal::CollisionGeometry& geometry, const pinocchio::SE3& pose, const Vector3d& n,
                                                    const Vector3d& w, const Vector3d& nearest_point)
        {
            GeometryVertices v;
            const Vector3d axis = pose.rotation().col(2);
            if (const auto* sphere = dynamic_cast<const coal::Sphere*>(&geometry))
            {
                v.points = {pose.translation()};
                v.radius = sphere->radius;
            }
            else if (const auto* capsule = dynamic_cast<const coal::Capsule*>(&geometry))
            {
                v.points = {pose.translation() - capsule->halfLength * axis, pose.translation() + capsule->halfLength * axis};
                v.radius = capsule->radius;
            }
            else if (const auto* box = dynamic_cast<const coal::Box*>(&geometry))
            {
                for (int i = 0; i < 8; ++i)
                    v.points.push_back(pose.act(Vector3d(box->halfSide.cwiseProduct(Vector3d(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1)))));
            }
            else if (const auto* cylinder = dynamic_cast<const coal::Cylinder*>(&geometry))
            {
                // the end discs reach r*sqrt(1 - s^2) along n, s = n'*axis; 0.05 keeps the derivative finite at s = 1 (at most 5 % of r larger)
                v.points = {pose.translation() - cylinder->halfLength * axis, pose.translation() + cylinder->halfLength * axis};
                const double r = cylinder->radius, s = n.dot(axis), s_dot = n.dot(w.cross(axis));
                v.radius = r * std::sqrt(1.0 + 0.05 * 0.05 - s * s);
                const double a = -r * r * s / v.radius, a_dot = -r * r * s_dot / v.radius * (1.0 + s * s * r * r / (v.radius * v.radius));
                v.moment = a * axis.cross(n);
                v.moment_dot = a_dot * axis.cross(n) + a * w.cross(axis).cross(n);
            }
            else v.points = {nearest_point};   // mesh: the closest point only
            return v;
        }

        // Shared by computeAllPairDistances and getAllPairDistances: one result per pair of vertices of every collision pair.
        static AllPairDistResult allVertexPairDistances(const pinocchio::Model& model, const pinocchio::GeometryModel& geom_model,
                                                        const pinocchio::Data& data, pinocchio::GeometryData& geom_data,
                                                        const Eigen::Ref<const VectorXd>& qdot, const bool with_grad, const bool with_graddot)
        {
            // Vertices more than broadphase_margin apart along the normal vector are not in the result, as they constrain nothing.
            constexpr double broadphase_margin = 0.3;  // [m]

            AllPairDistResult result;
            result.min_distance = std::numeric_limits<double>::max();
            for (std::size_t idx = 0; idx < geom_model.collisionPairs.size(); ++idx)
            {
                const auto &pair = geom_model.collisionPairs[idx];
                const std::size_t geom[2] = {pair.first, pair.second};
                const auto &gA = geom_model.geometryObjects[pair.first];
                const auto &gB = geom_model.geometryObjects[pair.second];
                if (gA.geometry->aabb_radius > 0.0 && gB.geometry->aabb_radius > 0.0)
                {
                    const Vector3d posA = geom_data.oMg[pair.first].act(Vector3d(gA.geometry->aabb_center));
                    const Vector3d posB = geom_data.oMg[pair.second].act(Vector3d(gB.geometry->aabb_center));
                    const double approx_dist = (posA - posB).norm() - gA.geometry->aabb_radius - gB.geometry->aabb_radius;
                    if (approx_dist > broadphase_margin)
                    {
                        if (approx_dist < result.min_distance)
                        {
                            result.min_distance = approx_dist;
                            result.min_index = -1;
                        }
                        continue;
                    }
                }
                // the result must not depend on the last call, whose GJK result is kept as the initial guess
                geom_data.distanceRequests[idx].cached_gjk_guess = Vector3d(1, 0, 0);
                geom_data.distanceRequests[idx].cached_support_func_guess.setZero();
                pinocchio::computeDistance(geom_model, geom_data, idx);
                const auto &res = geom_data.distanceResults[idx];
                Vector3d n = res.normal;   // from the first to the second geometry
                if (gA.geometry->getObjectType() == coal::OT_BVH && gB.geometry->getObjectType() == coal::OT_BVH)
                {
                    // coal sets no normal vector for a pair of meshes: along their nearest points
                    n = res.nearest_points[1] - res.nearest_points[0];
                    if (!(n.norm() > 1e-12)) continue;
                    n.normalize();
                }
                if (res.min_distance > broadphase_margin)
                {
                    if (res.min_distance < result.min_distance)
                    {
                        result.min_distance = res.min_distance;
                        result.min_index = -1;
                    }
                    continue;
                }

                // of every vertex: value = n'*p +- radius, and its gradient at a constant n
                VectorXd value[2];
                MatrixXd grad[2], grad_dot[2];
                for (int k = 0; k < 2; ++k)
                {
                    const auto &object = geom_model.geometryObjects[geom[k]];
                    const double sign = k == 0 ? 1.0 : -1.0;
                    MatrixXd J, J_dot;
                    Vector3d w = Vector3d::Zero();
                    if (with_grad || with_graddot)
                    {
                        J.setZero(6, qdot.size());
                        pinocchio::getJointJacobian(model, data, object.parentJoint, pinocchio::LOCAL_WORLD_ALIGNED, J);
                    }
                    if (with_graddot)
                    {
                        J_dot.setZero(6, qdot.size());
                        pinocchio::getJointJacobianTimeVariation(model, data, object.parentJoint, pinocchio::LOCAL_WORLD_ALIGNED, J_dot);
                        w = J.bottomRows<3>() * qdot;
                    }
                    const GeometryVertices vertices = getGeometryVertices(*object.geometry, geom_data.oMg[geom[k]], n, w, res.nearest_points[k]);
                    const int n_points = static_cast<int>(vertices.points.size());
                    value[k].resize(n_points);
                    MatrixXd f(6, n_points), f_dot(6, n_points);   // d(value)/dt = f'*(velocity of the joint frame)
                    for (int i = 0; i < n_points; ++i)
                    {
                        const Vector3d r = vertices.points[i] - data.oMi[object.parentJoint].translation();
                        value[k](i) = n.dot(vertices.points[i]) + sign * vertices.radius;
                        f.col(i) << n, r.cross(n) + sign * vertices.moment;
                        f_dot.col(i) << Vector3d::Zero(), w.cross(r).cross(n) + sign * vertices.moment_dot;
                    }
                    if (with_grad || with_graddot) grad[k] = J.transpose() * f;
                    if (with_graddot) grad_dot[k] = J_dot.transpose() * f + J.transpose() * f_dot;
                }

                for (int i = 0; i < value[0].size(); ++i)
                    for (int j = 0; j < value[1].size(); ++j)
                    {
                        const double distance = value[1](j) - value[0](i);
                        if (distance > broadphase_margin) continue;
                        if (distance < result.min_distance)
                        {
                            result.min_distance = distance;
                            result.min_index = static_cast<int>(result.results.size());
                        }
                        result.results.emplace_back();
                        PairDistResult& pr = result.results.back();
                        pr.setZero(static_cast<int>(qdot.size()));
                        pr.distance = distance;
                        if (with_grad || with_graddot) pr.grad = grad[1].col(j) - grad[0].col(i);
                        if (with_graddot) pr.grad_dot = grad_dot[1].col(j) - grad_dot[0].col(i);
                        pr.pair_index = static_cast<int>(idx);
                        pr.link1 = gA.name;
                        pr.link2 = gB.name;
                        pr.link1_id = static_cast<int>(gA.parentJoint);
                        pr.link2_id = static_cast<int>(gB.parentJoint);
                    }
            }
            return result;
        }

        // Shared by computeAllPairDistances and getAllPairDistances.
        static AllPairDistResult allPairDistances(const pinocchio::Model& model, const pinocchio::GeometryModel& geom_model,
                                                  const pinocchio::Data& data, pinocchio::GeometryData& geom_data,
                                                  const Eigen::Ref<const VectorXd>& qdot, const bool with_grad, const bool with_graddot, const bool is_per_link)
        {
            if (!is_per_link) return allVertexPairDistances(model, geom_model, data, geom_data, qdot, with_grad, with_graddot);

            AllPairDistResult result;
            const std::size_t nPairs = geom_model.collisionPairs.size();


            auto skew = [](const Vector3d &v)->Matrix3d{
                        return (Matrix3d() <<     0, -v.z(),  v.y(),
                                              v.z(),      0, -v.x(),
                                             -v.y(),  v.x(),     0).finished(); };

            // primitive pairs in the result: the closest one of each link pair
            std::vector<int> pair_indices;
            const int nJoints = model.njoints;
            MatrixXi closest = MatrixXi::Constant(nJoints, nJoints, -1);
            for (std::size_t idx = 0; idx < nPairs; ++idx)
            {
                // the result must not depend on the last call, whose GJK result is kept as the initial guess
                geom_data.distanceRequests[idx].cached_gjk_guess = Vector3d(1, 0, 0);
                geom_data.distanceRequests[idx].cached_support_func_guess.setZero();
                pinocchio::computeDistance(geom_model, geom_data, idx);
                const auto &pair = geom_model.collisionPairs[idx];
                const int jointA = geom_model.geometryObjects[pair.first].parentJoint;
                const int jointB = geom_model.geometryObjects[pair.second].parentJoint;
                int& closest_idx = closest(std::min(jointA, jointB), std::max(jointA, jointB));
                if (closest_idx < 0 || geom_data.distanceResults[idx].min_distance < geom_data.distanceResults[closest_idx].min_distance) closest_idx = idx;
            }
            for (int first = 0; first < nJoints; ++first)
                for (int second = first; second < nJoints; ++second)
                    if (closest(first, second) >= 0) pair_indices.push_back(closest(first, second));

            result.results.resize(pair_indices.size());
            for (std::size_t i = 0; i < pair_indices.size(); ++i)
            {
                const int idx = pair_indices[i];
                PairDistResult& pr = result.results[i];
                pr.setZero(static_cast<int>(qdot.size()));
                pr.pair_index = static_cast<int>(idx);

                const auto &pair = geom_model.collisionPairs[idx];
                const auto &gA   = geom_model.geometryObjects[pair.first];
                const auto &gB   = geom_model.geometryObjects[pair.second];
                pr.link1 = gA.name;
                pr.link2 = gB.name;
                pr.link1_id = static_cast<int>(gA.parentJoint);
                pr.link2_id = static_cast<int>(gB.parentJoint);

                const double pairDist = geom_data.distanceResults[idx].min_distance;
                pr.distance = pairDist;

                // Gradient for every pair when requested.
                if (with_grad || with_graddot)
                {
                    const int geomA = pair.first,  geomB = pair.second;
                    const int jointA = geom_model.geometryObjects[geomA].parentJoint;
                    const int jointB = geom_model.geometryObjects[geomB].parentJoint;

                    const auto &res = geom_data.distanceResults[idx];
                    const Vector3d pA = res.nearest_points[0];
                    const Vector3d pB = res.nearest_points[1];
                    const Vector3d pB_minus_pA = pB - pA;
                    const double witness_dist = pB_minus_pA.norm();
                    if (!std::isfinite(witness_dist) || witness_dist <= 1e-12) continue; // leave zero gradient
                    const Vector3d n = pB_minus_pA / witness_dist;

                    MatrixXd J_jointA = MatrixXd::Zero(6, qdot.size());
                    MatrixXd J_jointB = MatrixXd::Zero(6, qdot.size());
                    pinocchio::getJointJacobian(model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA);
                    pinocchio::getJointJacobian(model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB);

                    const Vector3d rAo = pA - data.oMi[jointA].translation();
                    const Vector3d rBo = pB - data.oMi[jointB].translation();

                    const MatrixXd JA = J_jointA.topRows<3>() - skew(rAo) * J_jointA.bottomRows<3>();
                    const MatrixXd JB = J_jointB.topRows<3>() - skew(rBo) * J_jointB.bottomRows<3>();

                    pr.grad = (n.transpose() * (JB - JA)).transpose();
                    if (pairDist < 0) pr.grad *= -1.0;

                    if (with_graddot)
                    {
                        MatrixXd J_jointA_dot = MatrixXd::Zero(6, qdot.size());
                        MatrixXd J_jointB_dot = MatrixXd::Zero(6, qdot.size());
                        pinocchio::getJointJacobianTimeVariation(model, data, jointA, pinocchio::LOCAL_WORLD_ALIGNED, J_jointA_dot);
                        pinocchio::getJointJacobianTimeVariation(model, data, jointB, pinocchio::LOCAL_WORLD_ALIGNED, J_jointB_dot);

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

        AllPairDistResult RobotData::computeAllPairDistances(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const bool is_per_link)
        {
            pinocchio::Data data = pinocchio::Data(pin().model);
            pinocchio::GeometryData& geom_data = pin().geom_data; // its allocation takes longer than the distances
            pinocchio::updateGeometryPlacements(pin().model, data, pin().geom_model, geom_data, q);
            if (with_grad || with_graddot) pinocchio::computeJointJacobians(pin().model, data, q);
            if (with_graddot) pinocchio::computeJointJacobiansTimeVariation(pin().model, data, q, qdot);
            return allPairDistances(pin().model, pin().geom_model, data, geom_data, qdot, with_grad, with_graddot, is_per_link);
        }

        ManipulabilityResult RobotData::computeManipulability(const Eigen::Ref<const VectorXd>& q, const Eigen::Ref<const VectorXd>& qdot, const bool& with_grad, const bool& with_graddot, const std::string& link_name)
        {
            const MatrixXd Jdot = with_graddot ? computeJacobianTimeVariation(q, qdot, link_name) : MatrixXd();
            return manipulability(computeJacobian(q, link_name), Jdot, with_grad, with_graddot, 0);
        }

        std::pair<VectorXd,VectorXd> RobotData::limitWithMargin(const VectorXd& lb, const VectorXd& ub, const double margin_ratio)
        {
            if (!(margin_ratio >= 0.0 && margin_ratio < 0.5)) throw std::invalid_argument("RobotData: margin_ratio of a joint limit must be in [0, 0.5)");
            const VectorXd range = ub - lb;
            const VectorXd margin = range.array().isFinite().select(margin_ratio * range, 0.0);
            return std::make_pair(lb + margin, ub - margin);
        }

        ManipulabilityResult RobotData::manipulability(const MatrixXd& J, const MatrixXd& Jdot, const bool with_grad, const bool with_graddot, const int joint_start)
        {
            const size_t dof = J.cols();
            ManipulabilityResult result;
            result.setZero(dof);

            // a link moved by fewer than six joints has zero manipulability at every configuration
            if((J.array() != 0.0).colwise().any().count() < 6) return result;
        
            MatrixXd JJt = J*J.transpose();
            result.manipulability = sqrt(std::max((JJt).determinant(), 0.0));
        
            if(with_grad || with_graddot)
            {
                MatrixXd JJt_inv = DyrosMath::PinvCOD(JJt);
                std::vector<MatrixXd> dJ_dq;
                dJ_dq.resize(dof);

                // dJ/dq_i from the columns J_j = [v_j; w_j]: [w_i x v_j; w_i x w_j] if the joint of q_i is not after the joint of q_j,
                // [w_j x v_i; 0] otherwise
                std::vector<int> joint_id(pin().model.nv);
                for(size_t k=1; k<pin().model.joints.size(); ++k)
                {
                    for(int v=0; v<pin().model.joints[k].nv(); ++v) joint_id[pin().model.joints[k].idx_v() + v] = k;
                }
                
                for(size_t i=0; i<dof; ++i)
                {
                    const Vector3d v_i = J.col(i).head(3), w_i = J.col(i).tail(3);
                    dJ_dq[i].setZero(6,dof);
                    for(size_t j=0; j<dof; ++j)
                    {
                        const Vector3d v_j = J.col(j).head(3), w_j = J.col(j).tail(3);
                        if(joint_id[joint_start + i] <= joint_id[joint_start + j]) dJ_dq[i].col(j) << w_i.cross(v_j), w_i.cross(w_j);
                        else dJ_dq[i].col(j).head(3) = w_j.cross(v_i);
                    }
        
                    result.grad(i) = result.manipulability * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                }
        
                if(with_graddot)
                {
                    double mani_dot = result.manipulability * (Jdot * J.transpose() * JJt_inv).trace();
        
                    MatrixXd JJt_dot = Jdot * J.transpose() + J * Jdot.transpose();
                    MatrixXd JJt_inv_dot = -(JJt_inv * JJt_dot * JJt_inv);
        
                    for(size_t i=0; i<dof; ++i)
                    {
                        // time derivative of dJ/dq_i: the same cross products with the columns Jdot_j = [v_dot_j; w_dot_j]
                        const Vector3d v_i = J.col(i).head(3), w_i = J.col(i).tail(3), v_dot_i = Jdot.col(i).head(3), w_dot_i = Jdot.col(i).tail(3);
                        MatrixXd dJ_dq_dot = MatrixXd::Zero(6,dof);
                        for(size_t j=0; j<dof; ++j)
                        {
                            const Vector3d v_j = J.col(j).head(3), w_j = J.col(j).tail(3), v_dot_j = Jdot.col(j).head(3), w_dot_j = Jdot.col(j).tail(3);
                            if(joint_id[joint_start + i] <= joint_id[joint_start + j]) dJ_dq_dot.col(j) << w_dot_i.cross(v_j) + w_i.cross(v_dot_j), w_dot_i.cross(w_j) + w_i.cross(w_dot_j);
                            else dJ_dq_dot.col(j).head(3) = w_dot_j.cross(v_i) + w_j.cross(v_dot_i);
                        }

                        result.grad_dot[i] = mani_dot * (dJ_dq[i] * J.transpose() * JJt_inv).trace();
                        result.grad_dot[i] += result.manipulability * (dJ_dq_dot * J.transpose() * JJt_inv + dJ_dq[i] * Jdot.transpose() * JJt_inv +
                                            dJ_dq[i] * J.transpose() * JJt_inv_dot).trace();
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
            if (joint_id == 0 || !pin().model.existJointName(name)) return -1;
            return static_cast<int>(pin().model.joints[joint_id].idx_q());
        }

        int RobotData::getJointVIndex(const std::string& name)
        {
            pinocchio::JointIndex joint_id = pin().model.getJointId(name);
            if (joint_id == 0 || !pin().model.existJointName(name)) return -1;
            return static_cast<int>(pin().model.joints[joint_id].idx_v());
        }

        void RobotData::setJointAccelerationLimit(const std::vector<std::tuple<std::string, double, double>>& joint_limits)
        {
            for (const auto& [name, lower, upper] : joint_limits)
            {
                const pinocchio::JointIndex joint_id = pin().model.getJointId(name);
                if (joint_id == 0 || !pin().model.existJointName(name))
                {
                    std::cerr << "\033[1;33m" << "Warning: Joint name " << name << " not found in URDF. Its acceleration limit is ignored." << "\033[0m" << std::endl;
                    continue;
                }
                if (!(lower < upper))
                {
                    std::cerr << "\033[1;33m" << "Warning: The acceleration limit of joint " << name << " needs lower < upper. It is ignored." << "\033[0m" << std::endl;
                    continue;
                }
                const auto& joint = pin().model.joints[joint_id];
                qddot_lb_.segment(joint.idx_v(), joint.nv()).setConstant(lower);
                qddot_ub_.segment(joint.idx_v(), joint.nv()).setConstant(upper);
            }
        }

        // values of joints given by name, written to the entries of these joints in a vector over the joint velocities
        static void setJointValues(const pinocchio::Model& model, const std::vector<std::pair<std::string, double>>& joint_values,
                                   const std::string& quantity, VectorXd& values)
        {
            for (const auto& [name, value] : joint_values)
            {
                const pinocchio::JointIndex joint_id = model.getJointId(name);
                if (joint_id == 0 || !model.existJointName(name))
                {
                    std::cerr << "\033[1;33m" << "Warning: Joint name " << name << " not found in URDF. Its " << quantity << " is ignored." << "\033[0m" << std::endl;
                    continue;
                }
                if (!std::isfinite(value) || value < 0.0)
                {
                    std::cerr << "\033[1;33m" << "Warning: The " << quantity << " of joint " << name << " needs a value of zero or more. It is ignored." << "\033[0m" << std::endl;
                    continue;
                }
                const auto& joint = model.joints[joint_id];
                values.segment(joint.idx_v(), joint.nv()).setConstant(value);
            }
        }

        // joint name with its entry of a vector over the joint velocities, for every joint
        static std::vector<std::pair<std::string, double>> getJointValues(const pinocchio::Model& model, const VectorXd& values)
        {
            std::vector<std::pair<std::string, double>> joint_values;
            for (pinocchio::JointIndex joint_id = 1; joint_id < static_cast<pinocchio::JointIndex>(model.njoints); ++joint_id)
            {
                const auto& joint = model.joints[joint_id];
                if (joint.nv() > 0) joint_values.emplace_back(model.names[joint_id], values(joint.idx_v()));
            }
            return joint_values;
        }

        void RobotData::setJointArmature(const std::vector<std::pair<std::string, double>>& joint_armature)
        {
            setJointValues(pin().model, joint_armature, "armature", joint_armature_);
        }

        void RobotData::setJointDamping(const std::vector<std::pair<std::string, double>>& joint_damping)
        {
            setJointValues(pin().model, joint_damping, "damping", joint_damping_);
        }

        void RobotData::setJointFriction(const std::vector<std::pair<std::string, double>>& joint_friction)
        {
            setJointValues(pin().model, joint_friction, "friction", joint_friction_);
        }

        std::vector<std::pair<std::string, double>> RobotData::getJointArmature() const
        {
            return getJointValues(pin().model, joint_armature_);
        }

        std::vector<std::pair<std::string, double>> RobotData::getJointDamping() const
        {
            return getJointValues(pin().model, joint_damping_);
        }

        std::vector<std::pair<std::string, double>> RobotData::getJointFriction() const
        {
            return getJointValues(pin().model, joint_friction_);
        }

        // Task space  
        Affine3d RobotData::getPose(const std::string& link_name) const
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (!pin().model.existFrame(link_name))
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
            if (!pin().model.existFrame(link_name))
            {
                std::cerr << "\033[1;31m" << "Error: Link name " << link_name << " not found in URDF." << "\033[0m" << std::endl;
                return MatrixXd::Zero(6,dof_);
            }
        
            return pinocchio::getFrameJacobian(pin().model, pin().data, link_index, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED);
        }
        
        MatrixXd RobotData::getJacobianTimeVariation(const std::string& link_name)
        {
            pinocchio::FrameIndex link_index = pin().model.getFrameId(link_name);
            if (!pin().model.existFrame(link_name))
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
            pinocchio::updateGeometryPlacements(pin().model, pin().data, pin().geom_model, pin().geom_data, q_);
            return minDistance(pin().model, pin().geom_model, pin().data, pin().geom_data, qdot_, with_grad, with_graddot, verbose);
        }
    
        AllPairDistResult RobotData::getAllPairDistances(const bool& with_grad, const bool& with_graddot, const bool is_per_link)
        {
            pinocchio::updateGeometryPlacements(pin().model, pin().data, pin().geom_model, pin().geom_data, q_);
            return allPairDistances(pin().model, pin().geom_model, pin().data, pin().geom_data, qdot_, with_grad, with_graddot, is_per_link);
        }

        ManipulabilityResult RobotData::getManipulability(const bool& with_grad, const bool& with_graddot, const std::string& link_name)
        {
            const MatrixXd Jdot = with_graddot ? getJacobianTimeVariation(link_name) : MatrixXd();
            return manipulability(getJacobian(link_name), Jdot, with_grad, with_graddot, 0);
        }
    } // namespace Manipulator
} // namespace drc
