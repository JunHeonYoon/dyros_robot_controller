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

#include "dyros_robot_controller/mobile_manipulator/QP_IK.h"
#include "dyros_robot_controller/mobile/robot_controller.h"
#include <cmath>

namespace drc
{
    namespace MobileManipulator
    {
        QPIK::QPIK(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                     QP::SolverType solver)
        : QP::QPBase(solver), robot_data_(robot_data), dt_(dt)
        {
            if (dt_ <= 1e-9) std::cerr << "[QPIK] WARNING: constructed with dt=" << dt_ << " (zero or near-zero)" << std::endl;
            actuator_dof_ = robot_data_->getActuatorDof();
            mani_dof_ = robot_data_->getManipulatorDof();
            mobi_dof_ = robot_data_->getMobileDof();
    
            // eta = (qdot_mani, base velocity) without the base velocity which the drive does not have
            const MatrixXd J_mobile = robot_data_->computeFKJacobian(robot_data_->getMobileJointPosition());
            for(int i=0; i<mani_dof_+3; ++i)
            {
                if(i < mani_dof_ || !J_mobile.row(i-mani_dof_).isZero()) eta_idx_.push_back(i);
            }
            eta_dof_ = eta_idx_.size();

            si_index_.eta_size              = eta_dof_;
            si_index_.slack_q_mani_min_size = mani_dof_;
            si_index_.slack_q_mani_max_size = mani_dof_;
            si_index_.slack_sing_size       = 1;
            si_index_.slack_sel_col_size    = 1;
            si_index_.con_q_mani_min_size   = mani_dof_;
            si_index_.con_q_mani_max_size   = mani_dof_;
            si_index_.con_sing_size         = 1;
            si_index_.con_sel_col_size      = 1;
            si_index_.con_base_vel_size     = eta_dof_ - mani_dof_;
            si_index_.con_base_acc_size     = 3;
    
            const int nx = si_index_.eta_size +
                           si_index_.slack_q_mani_min_size +
                           si_index_.slack_q_mani_max_size +
                           si_index_.slack_sing_size +
                           si_index_.slack_sel_col_size;
            const int nbound = nx;
            const int nineq = si_index_.con_q_mani_min_size +
                              si_index_.con_q_mani_max_size +
                              si_index_.con_sing_size +
                              si_index_.con_sel_col_size +
                              si_index_.con_base_vel_size +
                              si_index_.con_base_acc_size;
            const int neq = 0;
    
            QPBase::setQPsize(nx, nbound, nineq, neq);
    
            si_index_.eta_start               = 0;
            si_index_.slack_q_mani_min_start  = si_index_.eta_start              + si_index_.eta_size;
            si_index_.slack_q_mani_max_start  = si_index_.slack_q_mani_min_start + si_index_.slack_q_mani_min_size;
            si_index_.slack_sing_start        = si_index_.slack_q_mani_max_start + si_index_.slack_q_mani_max_size;
            si_index_.slack_sel_col_start     = si_index_.slack_sing_start       + si_index_.slack_sing_size;
            si_index_.con_q_mani_min_start    = 0;
            si_index_.con_q_mani_max_start    = si_index_.con_q_mani_min_start + si_index_.con_q_mani_min_size;
            si_index_.con_sing_start          = si_index_.con_q_mani_max_start + si_index_.con_q_mani_max_size;
            si_index_.con_sel_col_start       = si_index_.con_sing_start       + si_index_.con_sing_size;
            si_index_.con_base_vel_start      = si_index_.con_sel_col_start    + si_index_.con_sel_col_size;
            si_index_.con_base_acc_start      = si_index_.con_base_vel_start   + si_index_.con_base_vel_size;

            w_vel_damping_.setZero(mani_dof_+3);
            w_acc_damping_.setOnes(mani_dof_+3);
        }
    
        void QPIK::setTrackingWeight(const Vector6d w_tracking)
        {
            std::map<std::string, Vector6d> link_w_tracking;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_w_tracking[link_name] = w_tracking;
            }
            link_w_tracking_ = link_w_tracking;
        }

        void QPIK::setWeight(const std::map<std::string, Vector6d>& link_w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            link_w_tracking_ = link_w_tracking;
            setJointVelWeight(w_vel_damping);
            setJointAccWeight(w_acc_damping);
        }

        void QPIK::setWeight(const Vector6d& w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            setTrackingWeight(w_tracking);
            setJointVelWeight(w_vel_damping);
            setJointAccWeight(w_acc_damping);
        }

        void QPIK::setDesiredTaskVel(const std::map<std::string, Vector6d> &link_xdot_desired)
        {
            link_xdot_desired_ = link_xdot_desired;
        }

        bool QPIK::getOptJointVel(Eigen::Ref<Eigen::VectorXd> opt_eta, QP::TimeDuration &time_status)
        {
            SuhanBenchmark total_timer;
            if(opt_eta.size() != actuator_dof_)
            {
                std::cerr << "Size of opt_eta(" << opt_eta.size() << ") is not same as actuator_dof_(" << actuator_dof_ << ")" << std::endl;
                time_status.setZero();
                return false;
            }
            // qdot_actuated = S_eta * eta
            const auto actuator_idx = robot_data_->getActuatorIndex();
            MatrixXd S_eta = MatrixXd::Zero(actuator_dof_, mani_dof_+3);
            S_eta.block(actuator_idx.mani_start, 0, mani_dof_, mani_dof_).setIdentity();
            S_eta.block(actuator_idx.mobi_start, mani_dof_, mobi_dof_, 3) = Mobile::RobotController(robot_data_).computeIKJacobian();
            S_eta_ = S_eta(Eigen::all, eta_idx_);

            // one self collision row per pair of vertices of the collision pairs
            dist_data_ = robot_data_->mani.getAllPairDistances(true, false, false);
            if(static_cast<int>(dist_data_.results.size()) > si_index_.con_sel_col_size)
            {
                si_index_.con_sel_col_size   = dist_data_.results.size();
                si_index_.con_base_vel_start = si_index_.con_sel_col_start  + si_index_.con_sel_col_size;
                si_index_.con_base_acc_start = si_index_.con_base_vel_start + si_index_.con_base_vel_size;
                QPBase::setQPsize(nx_, nbc_, si_index_.con_base_acc_start + si_index_.con_base_acc_size, neqc_);
            }
            MatrixXd sol;
            if(!solveQP(sol, time_status))
            {
                opt_eta.setZero();
                time_status.setZero();
                return false;
            }
            else
            {
                const VectorXd eta_sol = sol.block(si_index_.eta_start,0,si_index_.eta_size,1);
                if(!eta_sol.allFinite())
                {
                    std::cerr << "QP IK returned non-finite actuator velocity." << std::endl;
                    opt_eta.setZero();
                    time_status.setZero();
                    return false;
                }
                opt_eta = S_eta_ * eta_sol;
                time_status.total = total_timer.elapsed();
                return true;
            }
        }
        
        void QPIK::setCost()
        {
            P_ds_.setZero(nx_, nx_);
            q_ds_.setZero(nx_);

            // for task space velocity tracking
            for(const auto& [link_name, xdot_desired] : link_xdot_desired_)
            {
                const MatrixXd J_i_tilda = robot_data_->getJacobianActuated(link_name) * S_eta_;
                Vector6d w_tracking; w_tracking.setConstant(1.0);

                auto iter = link_w_tracking_.find(link_name);
                if(iter != link_w_tracking_.end()) w_tracking = iter->second;

                P_ds_.block(si_index_.eta_start,si_index_.eta_start,si_index_.eta_size,si_index_.eta_size) += 2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * J_i_tilda;
                q_ds_.segment(si_index_.eta_start,si_index_.eta_size) += -2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * xdot_desired;
            }

            // for actuator velocity damping: || eta ||_W2^2
            const VectorXd w_vel_damping = w_vel_damping_(eta_idx_);
            const VectorXd w_acc_damping = w_acc_damping_(eta_idx_);
            P_ds_.block(si_index_.eta_start,si_index_.eta_start,si_index_.eta_size,si_index_.eta_size) +=
                2.0 * w_vel_damping.asDiagonal();

            const double dt_sq_inv = 1.0 / (dt_ * dt_);

            // for actuator acceleration damping: || (eta - eta_now) / dt ||_W3^2
            VectorXd eta(mani_dof_+3);
            eta << robot_data_->getManiJointVelocity(), robot_data_->getMobileBaseVel();
            const VectorXd eta_now = eta(eta_idx_);
            P_ds_.block(si_index_.eta_start,
                        si_index_.eta_start,
                        si_index_.eta_size,
                        si_index_.eta_size) += 2.0 * dt_sq_inv * w_acc_damping.asDiagonal();
            q_ds_.segment(si_index_.eta_start, si_index_.eta_size) +=
                -2.0 * dt_sq_inv * w_acc_damping.asDiagonal() * eta_now;

            // for slack
            q_ds_.segment(si_index_.slack_q_mani_min_start,si_index_.slack_q_mani_min_size) = VectorXd::Constant(si_index_.slack_q_mani_min_size, QP::MOBILE_MANIPULATOR_SLACK_WEIGHT);
            q_ds_.segment(si_index_.slack_q_mani_max_start,si_index_.slack_q_mani_max_size) = VectorXd::Constant(si_index_.slack_q_mani_max_size, QP::MOBILE_MANIPULATOR_SLACK_WEIGHT);
            q_ds_(si_index_.slack_sing_start) = QP::MOBILE_MANIPULATOR_SLACK_WEIGHT;
            q_ds_(si_index_.slack_sel_col_start) = QP::MOBILE_MANIPULATOR_SLACK_WEIGHT;
        }
    
        void QPIK::setBoundConstraint()    
        {
            l_bound_ds_.setConstant(nbc_,-QP::DRC_QP_INFTY);
            u_bound_ds_.setConstant(nbc_,QP::DRC_QP_INFTY);
            
            // Manipulator Joint Velocity Limit
            const auto [qdot_mani_min, qdot_mani_max] = robot_data_->mani.getJointVelocityLimit(QP::JOINT_LIMIT_MARGIN);

            l_bound_ds_.segment(si_index_.eta_start,
                                mani_dof_) = qdot_mani_min;
                                // mani_dof_) = robot_data_->getJointVelocityLimit().first.segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            u_bound_ds_.segment(si_index_.eta_start,
                                mani_dof_) = qdot_mani_max;
                                // mani_dof_) = robot_data_->getJointVelocityLimit().second.segment(robot_data_->getJointIndex().mani_start,mani_dof_);

            // for slack
            l_bound_ds_.segment(si_index_.slack_q_mani_min_start,si_index_.slack_q_mani_min_size).setZero();
            l_bound_ds_.segment(si_index_.slack_q_mani_max_start,si_index_.slack_q_mani_max_size).setZero();
            l_bound_ds_(si_index_.slack_sing_start) = 0.0;
            l_bound_ds_(si_index_.slack_sel_col_start) = 0.0;
        }
    
        void QPIK::setIneqConstraint()    
        {
            A_ineq_ds_.setZero(nineqc_, nx_);
            l_ineq_ds_.setConstant(nineqc_,-QP::DRC_QP_INFTY);
            u_ineq_ds_.setConstant(nineqc_,QP::DRC_QP_INFTY);

            const double alpha = QP::CBF_ALPHA;
    
            // Manipulator Joint Angle Limit (CBF)
            const auto [q_mani_min, q_mani_max] = robot_data_->mani.getJointPositionLimit(QP::JOINT_LIMIT_MARGIN);
            // const VectorXd q_mani_min = robot_data_->getJointPositionLimit().first.segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            // const VectorXd q_mani_max = robot_data_->getJointPositionLimit().second.segment(robot_data_->getJointIndex().mani_start,mani_dof_);
           
            const VectorXd q_mani = robot_data_->getJointPosition().segment(robot_data_->getJointIndex().mani_start,mani_dof_);
            
                
            A_ineq_ds_.block(si_index_.con_q_mani_min_start,
                             si_index_.eta_start,
                             si_index_.con_q_mani_min_size, 
                             mani_dof_) = MatrixXd::Identity(si_index_.con_q_mani_min_size, mani_dof_);
            A_ineq_ds_.block(si_index_.con_q_mani_min_start,
                             si_index_.slack_q_mani_min_start,
                             si_index_.con_q_mani_min_size, 
                             si_index_.slack_q_mani_min_size) = MatrixXd::Identity(si_index_.con_q_mani_min_size, si_index_.slack_q_mani_min_size);
            l_ineq_ds_.segment(si_index_.con_q_mani_min_start, 
                               si_index_.con_q_mani_min_size) = - alpha*(q_mani - q_mani_min);
    
            A_ineq_ds_.block(si_index_.con_q_mani_max_start,
                             si_index_.eta_start,
                             si_index_.con_q_mani_max_size, 
                             mani_dof_) = -MatrixXd::Identity(si_index_.con_q_mani_min_size, mani_dof_);
            A_ineq_ds_.block(si_index_.con_q_mani_max_start,
                             si_index_.slack_q_mani_max_start,
                             si_index_.con_q_mani_max_size, 
                             si_index_.slack_q_mani_max_size) = MatrixXd::Identity(si_index_.con_q_mani_max_size, si_index_.slack_q_mani_max_size);
            l_ineq_ds_.segment(si_index_.con_q_mani_max_start, 
                               si_index_.con_q_mani_max_size) = - alpha*(q_mani_max - q_mani);
    
            // singularity avoidance (CBF)
            // Manipulator::ManipulabilityResult mani_result = robot_data_->getManipulability(true, false, link_name_);
    
            // A_ineq_ds_.block(si_index_.con_sing_start, 
            //                  si_index_.eta_start + robot_data_->getActuatorIndex().mani_start,
            //                  si_index_.con_sing_size, 
            //                  mani_dof_) = mani_result.grad.transpose();
            // A_ineq_ds_.block(si_index_.con_sing_start, 
            //                  si_index_.slack_sing_start,
            //                  si_index_.con_sing_size, 
            //                  si_index_.slack_sing_size) = MatrixXd::Identity(si_index_.con_sing_size, si_index_.slack_sing_size);
            // l_ineq_ds_(si_index_.con_sing_start) = - alpha*(mani_result.manipulability -0.01);
    
            // self collision avoidance (CBF)
            for(size_t i=0; i<dist_data_.results.size(); ++i)
            {
                const auto& dist_data = dist_data_.results[i];
                // Skip the CBF row when the distance Jacobian becomes undefined.
                if(!std::isfinite(dist_data.distance) || !dist_data.grad.allFinite() || dist_data.grad.squaredNorm() <= 1e-12) continue;

                const int row = si_index_.con_sel_col_start + i;
                A_ineq_ds_.block(row, si_index_.eta_start, 1, mani_dof_) = dist_data.grad.transpose();
                A_ineq_ds_(row, si_index_.slack_sel_col_start) = 1.0;
                l_ineq_ds_(row) = -alpha * (dist_data.distance - QP::COLLISION_MARGIN);
            }

            // Mobile base velocity limit
            const auto& param = robot_data_->getKineParam();

            A_ineq_ds_.block(si_index_.con_base_vel_start,
                             si_index_.eta_start + mani_dof_,
                             si_index_.con_base_vel_size,
                             si_index_.con_base_vel_size).setIdentity();
            VectorXd eta_max = VectorXd::Zero(mani_dof_+3);
            eta_max.tail(3) << param.max_lin_speed, param.max_lin_speed, param.max_ang_speed;
            const VectorXd vel_limit = eta_max(eta_idx_).tail(si_index_.con_base_vel_size);
            l_ineq_ds_.segment(si_index_.con_base_vel_start, si_index_.con_base_vel_size) = -vel_limit;
            u_ineq_ds_.segment(si_index_.con_base_vel_start, si_index_.con_base_vel_size) = vel_limit;
            
            // // Mobile base acceleration Limit
            // A_ineq_ds_.block(si_index_.con_base_acc_start,
            //                  si_index_.eta_start + mobi_start,
            //                  si_index_.con_base_acc_size,
            //                  mobi_dof_) = J_mobile;
            // const Vector3d base_vel = robot_data_->getMobileBaseVel();
            // Vector3d acc_limit;
            // acc_limit << param.max_lin_acc, param.max_lin_acc, param.max_ang_acc;
            // const double inv_alpha = 1.0 / alpha;
            // const Vector3d acc_delta = acc_limit * inv_alpha;
            // l_ineq_ds_.segment(si_index_.con_base_acc_start, si_index_.con_base_acc_size) = base_vel - acc_delta;
            // u_ineq_ds_.segment(si_index_.con_base_acc_start, si_index_.con_base_acc_size) = base_vel + acc_delta;
        }
    
        void QPIK::setEqConstraint()    
        {
            A_eq_ds_.setZero(neqc_, nx_);
            b_eq_ds_.setZero(neqc_);
        }
    } // namespace MobileManipulator
} // namespace drc
