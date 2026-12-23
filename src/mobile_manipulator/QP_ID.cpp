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

#include "dyros_robot_controller/mobile_manipulator/QP_ID.h"
#include "dyros_robot_controller/mobile/robot_controller.h"
#include <cmath>
#include <stdexcept>

namespace drc
{
    namespace MobileManipulator
    {
        QPID::QPID(std::shared_ptr<MobileManipulator::RobotData> robot_data, const double dt,
                     QP::SolverType solver)
        : QP::QPBase(solver), robot_data_(robot_data), dt_(dt)
        {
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

            const auto& param = robot_data_->getKineParam();
            VectorXd eta_max(mani_dof_+3), eta_dot_max(mani_dof_+3);
            eta_max << robot_data_->mani.getJointVelocityLimit().second, param.max_lin_speed, param.max_lin_speed, param.max_ang_speed;
            eta_dot_max << robot_data_->mani.getJointAccelerationLimit().second, param.max_lin_acc, param.max_lin_acc, param.max_ang_acc;
            eta_max_ = eta_max(eta_idx_);
            eta_dot_max_ = eta_dot_max(eta_idx_);

            si_index_.eta_dot_size             = eta_dof_;
            si_index_.torque_size              = mani_dof_;
            si_index_.con_dyn_size             = mani_dof_;
            si_index_.con_q_mani_min_size      = mani_dof_;
            si_index_.con_q_mani_max_size      = mani_dof_;
            si_index_.con_qdot_mani_min_size   = mani_dof_;
            si_index_.con_qdot_mani_max_size   = mani_dof_;
            si_index_.con_sel_col_size         = robot_data_->mani.computeAllPairDistances(robot_data_->getManiJointPosition(), robot_data_->getManiJointVelocity(), false, false, false).results.size();
            si_index_.con_base_pos_min_size    = 2;
            si_index_.con_base_pos_max_size    = 2;
            si_index_.con_base_vel_min_size    = eta_dof_ - mani_dof_;
            si_index_.con_base_vel_max_size    = eta_dof_ - mani_dof_;
            setQPIndex(1);

            w_vel_damping_.setOnes(mani_dof_+3);
            w_acc_damping_.setOnes(mani_dof_+3);
        }

        void QPID::setQPIndex(const int num_links)
        {
            si_index_.con_sing_size = num_links;

            const int nx = si_index_.eta_dot_size + 
                           si_index_.torque_size;
            const int nbound = nx;
            const int nineq = si_index_.con_q_mani_min_size +
                              si_index_.con_q_mani_max_size +
                              si_index_.con_qdot_mani_min_size +
                              si_index_.con_qdot_mani_max_size +
                              si_index_.con_sing_size +
                              si_index_.con_sel_col_size +
                              si_index_.con_base_pos_min_size +
                              si_index_.con_base_pos_max_size +
                              si_index_.con_base_vel_min_size +
                              si_index_.con_base_vel_max_size;
            const int neq = si_index_.con_dyn_size;
    
            QPBase::setQPsize(nx, nbound, nineq, neq);
    
            si_index_.eta_dot_start             = 0;
            si_index_.torque_start              = si_index_.eta_dot_start             + si_index_.eta_dot_size;
            si_index_.con_dyn_start             = 0;
            si_index_.con_q_mani_min_start      = 0;
            si_index_.con_q_mani_max_start      = si_index_.con_q_mani_min_start    + si_index_.con_q_mani_min_size;
            si_index_.con_qdot_mani_min_start   = si_index_.con_q_mani_max_start    + si_index_.con_q_mani_max_size;
            si_index_.con_qdot_mani_max_start   = si_index_.con_qdot_mani_min_start + si_index_.con_qdot_mani_min_size;
            si_index_.con_sing_start            = si_index_.con_qdot_mani_max_start + si_index_.con_qdot_mani_max_size;
            si_index_.con_sel_col_start         = si_index_.con_sing_start          + si_index_.con_sing_size;
            si_index_.con_base_pos_min_start    = si_index_.con_sel_col_start       + si_index_.con_sel_col_size;
            si_index_.con_base_pos_max_start    = si_index_.con_base_pos_min_start  + si_index_.con_base_pos_min_size;
            si_index_.con_base_vel_min_start    = si_index_.con_base_pos_max_start  + si_index_.con_base_pos_max_size;
            si_index_.con_base_vel_max_start    = si_index_.con_base_vel_min_start  + si_index_.con_base_vel_min_size;
        }
        
        void QPID::setTrackingWeight(const Vector6d w_tracking)
        {
            std::map<std::string, Vector6d> link_w_tracking;
            for(const auto& link_name : robot_data_->getLinkFrameVector())
            {
                link_w_tracking[link_name] = w_tracking;
            }
            link_w_tracking_ = link_w_tracking;
        }

        void QPID::setWeight(const Vector6d w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            if(w_vel_damping.size() != mani_dof_+3 || w_acc_damping.size() != mani_dof_+3)
                throw std::invalid_argument("QPID: w_vel_damping and w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
            setTrackingWeight(w_tracking);
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setWeight(const std::map<std::string, Vector6d> link_w_tracking,
                             const Eigen::Ref<const VectorXd>& w_vel_damping,
                             const Eigen::Ref<const VectorXd>& w_acc_damping)
        {
            if(w_vel_damping.size() != mani_dof_+3 || w_acc_damping.size() != mani_dof_+3)
                throw std::invalid_argument("QPID: w_vel_damping and w_acc_damping must have mani_dof + 3 entries, [manipulator; v_x, v_y, w]");
            link_w_tracking_ = link_w_tracking;
            w_vel_damping_ = w_vel_damping;
            w_acc_damping_ = w_acc_damping;
        }

        void QPID::setDesiredTaskAcc(const std::map<std::string, Vector6d> &link_xddot_desired)
        {
            link_xddot_desired_ = link_xddot_desired;
            if(static_cast<int>(link_xddot_desired_.size()) != si_index_.con_sing_size) setQPIndex(link_xddot_desired_.size());
        }
    
        bool QPID::getOptJoint(Eigen::Ref<Eigen::VectorXd> opt_etadot, Eigen::Ref<Eigen::VectorXd> opt_torque, QP::TimeDuration &time_status)
        {
            SuhanBenchmark total_timer;
            if(opt_etadot.size() != actuator_dof_ || opt_torque.size() != actuator_dof_)
            {
                std::cerr << "Size of opt_etadot(" << opt_etadot.size() << ") or opt_torque(" << opt_torque.size() << ") are not same as actuator_dof_(" << actuator_dof_ << ")" << std::endl;
                time_status.setZero();
                return false;
            }
            updateModel();
            updateSelfCollision();
            MatrixXd sol;
            if(!solveQP(sol, time_status))
            {
                opt_etadot.setZero();
                opt_torque.setZero();
                time_status.setZero();
                return false;
            }
            else
            {
                setOutput(sol.block(si_index_.eta_dot_start,0,si_index_.eta_dot_size,1),
                          sol.block(si_index_.torque_start,0,si_index_.torque_size,1), opt_etadot, opt_torque);
                time_status.total = total_timer.elapsed();
                return true;
            }
        }


        void QPID::getJoint(const Eigen::Ref<const VectorXd>& eta_dot, Eigen::Ref<Eigen::VectorXd> opt_etadot, Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            updateModel();
            setOutput(eta_dot, M_tilda_ * eta_dot + g_tilda_, opt_etadot, opt_torque);
        }

        VectorXd QPID::getEta() const
        {
            VectorXd eta(mani_dof_+3);
            eta << robot_data_->getManiJointVelocity(), robot_data_->getMobileBaseVel();
            return eta(eta_idx_);
        }

        void QPID::updateModel()
        {
            const auto joint_idx = robot_data_->getJointIndex();
            const auto actuator_idx = robot_data_->getActuatorIndex();
            eta_ = getEta();

            MatrixXd S_eta = MatrixXd::Zero(actuator_dof_, mani_dof_+3);
            S_eta.block(actuator_idx.mani_start, 0, mani_dof_, mani_dof_).setIdentity();
            S_eta.block(actuator_idx.mobi_start, mani_dof_, mobi_dof_, 3) = Mobile::RobotController(robot_data_).computeIKJacobian();
            S_eta_ = S_eta(Eigen::all, eta_idx_);

            const VectorXd qdot_virtual = robot_data_->getVirtualJointVelocity();
            S_dot_eta_.setZero(robot_data_->getDof());
            S_dot_eta_.segment(joint_idx.virtual_start, 2) << -qdot_virtual(2)*qdot_virtual(1), qdot_virtual(2)*qdot_virtual(0);

            M_tilda_ = robot_data_->getMassMatrixActuated().middleRows(actuator_idx.mani_start, mani_dof_) * S_eta_;
            g_tilda_ = (robot_data_->getNonlinearEffects() + robot_data_->getMassMatrix() * S_dot_eta_).segment(joint_idx.mani_start, mani_dof_);
        }

        void QPID::updateSelfCollision()
        {
            dist_data_ = robot_data_->mani.computeAllPairDistances(robot_data_->getManiJointPosition(), robot_data_->getManiJointVelocity(), true, true, false);
            const int size = dist_data_.results.size();
            if(size > si_index_.con_sel_col_size)
            {
                si_index_.con_sel_col_size = size;
                setQPIndex(si_index_.con_sing_size);
            }
        }

        void QPID::setOutput(const Eigen::Ref<const VectorXd>& eta_dot, const Eigen::Ref<const VectorXd>& torque,
                             Eigen::Ref<Eigen::VectorXd> opt_etadot, Eigen::Ref<Eigen::VectorXd> opt_torque)
        {
            const auto actuator_idx = robot_data_->getActuatorIndex();
            const auto& param = robot_data_->getKineParam();

            opt_etadot = S_eta_ * eta_dot;
            if(param.type == Mobile::DriveType::Caster) // S_eta_dot * eta: J_mobile^{-1} depends on the steering angles
            {
                const VectorXd qdot_mobile = (S_eta_ * eta_).segment(actuator_idx.mobi_start, mobi_dof_);
                for(int i=0; i<mobi_dof_; i+=2)
                {
                    opt_etadot(actuator_idx.mobi_start+i)   -= param.wheel_radius / param.wheel_offset * qdot_mobile(i) * qdot_mobile(i+1);
                    opt_etadot(actuator_idx.mobi_start+i+1) += param.wheel_offset / param.wheel_radius * qdot_mobile(i) * (qdot_mobile(i) + eta_(eta_dof_-1));
                }
            }
            opt_torque.setZero();
            opt_torque.segment(actuator_idx.mani_start, mani_dof_) = torque;

            eta_dot_prev_ = eta_dot;
            torque_prev_ = torque;
        }
    
        void QPID::setCost()
        {
            P_ds_.setZero(nx_, nx_);
            q_ds_.setZero(nx_);
            
            // for task space acceleration tracking
            for(const auto& [link_name, xddot_desired] : link_xddot_desired_)
            {
                const MatrixXd J_i_tilda = robot_data_->getJacobianActuated(link_name) * S_eta_;
                const VectorXd J_i_tilda_dot_eta = robot_data_->getJacobianActuatedTimeVariation(link_name) * (S_eta_ * eta_) + robot_data_->getJacobian(link_name) * S_dot_eta_;
                Vector6d w_tracking; w_tracking.setConstant(1.0);

                auto iter = link_w_tracking_.find(link_name);
                if(iter != link_w_tracking_.end()) w_tracking = iter->second;

                P_ds_.block(si_index_.eta_dot_start,si_index_.eta_dot_start,si_index_.eta_dot_size,si_index_.eta_dot_size) += 2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * J_i_tilda;
                q_ds_.segment(si_index_.eta_dot_start,si_index_.eta_dot_size) += -2.0 * J_i_tilda.transpose() * w_tracking.asDiagonal() * (xddot_desired - J_i_tilda_dot_eta);
            }
            
            // for velocity/acceleration damping
            const VectorXd w_vel_damping = w_vel_damping_(eta_idx_);
            const VectorXd w_acc_damping = w_acc_damping_(eta_idx_);
            P_ds_.block(si_index_.eta_dot_start,
                        si_index_.eta_dot_start,
                        si_index_.eta_dot_size,
                        si_index_.eta_dot_size) += 2.0 * w_acc_damping.asDiagonal().toDenseMatrix()
                                                  + 2.0 * dt_ * dt_ * w_vel_damping.asDiagonal().toDenseMatrix();
            q_ds_.segment(si_index_.eta_dot_start, si_index_.eta_dot_size) +=
                2.0 * dt_ * w_vel_damping.asDiagonal().toDenseMatrix() * eta_;

            // for input change
            if(torque_prev_.size() == mani_dof_)
            {
                const int base_start = si_index_.eta_dot_start + mani_dof_;
                const int base_dof = eta_dof_ - mani_dof_;
                P_ds_.block(si_index_.torque_start, si_index_.torque_start, si_index_.torque_size, si_index_.torque_size) += 2.0 * QP::INPUT_CHANGE_WEIGHT * MatrixXd::Identity(si_index_.torque_size, si_index_.torque_size);
                P_ds_.block(base_start, base_start, base_dof, base_dof) += 2.0 * QP::INPUT_CHANGE_WEIGHT * MatrixXd::Identity(base_dof, base_dof);
                q_ds_.segment(si_index_.torque_start, si_index_.torque_size) += -2.0 * QP::INPUT_CHANGE_WEIGHT * torque_prev_;
                q_ds_.segment(base_start, base_dof) += -2.0 * QP::INPUT_CHANGE_WEIGHT * eta_dot_prev_.tail(base_dof);
            }
        }
    
        void QPID::setBoundConstraint()    
        {
            l_bound_ds_.setConstant(nbc_,-QP::DRC_QP_INFTY);
            u_bound_ds_.setConstant(nbc_,QP::DRC_QP_INFTY);

            // for acceleration limit
            l_bound_ds_.segment(si_index_.eta_dot_start, si_index_.eta_dot_size) = (-eta_dot_max_).cwiseMax(-QP::DRC_QP_INFTY);
            u_bound_ds_.segment(si_index_.eta_dot_start, si_index_.eta_dot_size) = eta_dot_max_.cwiseMin(QP::DRC_QP_INFTY);

            // for torque limit
            const auto torque_lim = robot_data_->mani.getJointEffortLimit();
            l_bound_ds_.segment(si_index_.torque_start, si_index_.torque_size) = torque_lim.first;
            u_bound_ds_.segment(si_index_.torque_start, si_index_.torque_size) = torque_lim.second;
        }
    
        void QPID::setIneqConstraint()    
        {
            A_ineq_ds_.setZero(nineqc_, nx_);
            l_ineq_ds_.setConstant(nineqc_,-QP::DRC_QP_INFTY);
            u_ineq_ds_.setConstant(nineqc_,QP::DRC_QP_INFTY);

            const double alpha = QP::HOCBF_ALPHA;
    
            // Manipulator Joint Angle Limit
            const auto q_lim = robot_data_->mani.getJointPositionLimit();
            const VectorXd q_mani_min = q_lim.first.array() + QP::MIN_JOINT_LIMIT_DISTANCE;
            const VectorXd q_mani_max = q_lim.second.array() - QP::MIN_JOINT_LIMIT_DISTANCE;
    
            const VectorXd q_mani = robot_data_->getManiJointPosition();
            const VectorXd qdot_mani = robot_data_->getManiJointVelocity();
            
            A_ineq_ds_.block(si_index_.con_q_mani_min_start, 
                             si_index_.eta_dot_start,
                             si_index_.con_q_mani_min_size, 
                             mani_dof_) = MatrixXd::Identity(si_index_.con_q_mani_min_size, mani_dof_);
            l_ineq_ds_.segment(si_index_.con_q_mani_min_start, 
                               si_index_.con_q_mani_min_size) = -(alpha+alpha)*qdot_mani - alpha*alpha*(q_mani - q_mani_min);
    
            A_ineq_ds_.block(si_index_.con_q_mani_max_start, 
                             si_index_.eta_dot_start,
                             si_index_.con_q_mani_max_size, 
                             mani_dof_) = -MatrixXd::Identity(si_index_.con_q_mani_max_size, mani_dof_);
            l_ineq_ds_.segment(si_index_.con_q_mani_max_start, 
                               si_index_.con_q_mani_max_size) = +(alpha+alpha)*qdot_mani - alpha*alpha*(q_mani_max - q_mani);
    
            // Manipulator Joint Velocity Limit
            const VectorXd qdot_mani_max = eta_max_.head(mani_dof_);
    
            A_ineq_ds_.block(si_index_.con_qdot_mani_min_start, 
                             si_index_.eta_dot_start,
                             si_index_.con_qdot_mani_min_size, 
                             mani_dof_) = MatrixXd::Identity(si_index_.con_qdot_mani_min_size, mani_dof_);
            l_ineq_ds_.segment(si_index_.con_qdot_mani_min_start, 
                               si_index_.con_qdot_mani_min_size) = -alpha*(qdot_mani + qdot_mani_max);
    
            A_ineq_ds_.block(si_index_.con_qdot_mani_max_start, 
                             si_index_.eta_dot_start,
                             si_index_.con_qdot_mani_max_size, 
                             mani_dof_) = -MatrixXd::Identity(si_index_.con_qdot_mani_max_size, mani_dof_);
            l_ineq_ds_.segment(si_index_.con_qdot_mani_max_start, si_index_.con_qdot_mani_max_size) = -alpha*(qdot_mani_max - qdot_mani);
    
            // singularity and self collision avoidance
            auto setCBF = [&](const int row, const double h, const VectorXd& grad, const VectorXd& grad_dot)
            {
                A_ineq_ds_.block(row, si_index_.eta_dot_start, 1, mani_dof_) = grad.transpose();
                l_ineq_ds_(row) = -grad_dot.dot(qdot_mani) - (alpha + alpha)*grad.dot(qdot_mani) - alpha*alpha*h;
            };

            int row = si_index_.con_sing_start;
            for(const auto& [link_name, xddot_desired] : link_xddot_desired_)
            {
                const auto mani_data = robot_data_->getManipulability(true, true, link_name);
                if(!mani_data.grad.isZero()) setCBF(row, mani_data.manipulability - QP::MIN_MANIPULABILITY, mani_data.grad, mani_data.grad_dot);
                ++row;
            }

            for(size_t i=0; i<dist_data_.results.size(); ++i)
            {
                const auto& dist_data = dist_data_.results[i];
                // Skip the CBF row when the distance Jacobian becomes undefined.
                if(!std::isfinite(dist_data.distance) || !dist_data.grad.allFinite() || !dist_data.grad_dot.allFinite() || dist_data.grad.squaredNorm() <= 1e-12) continue;
                setCBF(si_index_.con_sel_col_start + i, dist_data.distance - QP::MIN_DISTANCE, dist_data.grad, dist_data.grad_dot);
            }
            
            // Mobile base position limit
            const int base_start = si_index_.eta_dot_start + mani_dof_;
            const int base_dof = eta_dof_ - mani_dof_;
            const VectorXd q_virtual = robot_data_->getVirtualJointPosition();
            const Vector2d base_pos = q_virtual.head(2);
            const Matrix2d R = Eigen::Rotation2Dd(q_virtual(2)).toRotationMatrix();
            const Vector2d base_pos_dot = robot_data_->getVirtualJointVelocity().head(2);
            const Vector2d R_dot_vel = S_dot_eta_.segment(robot_data_->getJointIndex().virtual_start, 2);
            const auto base_pos_lim = robot_data_->getJointPositionLimit(); // limits of the virtual joints of the URDF
            const Vector2d base_pos_min = base_pos_lim.first.segment(robot_data_->getJointIndex().virtual_start, 2);
            const Vector2d base_pos_max = base_pos_lim.second.segment(robot_data_->getJointIndex().virtual_start, 2);

            A_ineq_ds_.block(si_index_.con_base_pos_min_start, base_start, si_index_.con_base_pos_min_size, base_dof-1) = R.leftCols(base_dof-1);
            l_ineq_ds_.segment(si_index_.con_base_pos_min_start,
                               si_index_.con_base_pos_min_size) = (-R_dot_vel - (alpha+alpha)*base_pos_dot).array() - alpha*alpha*(base_pos - base_pos_min).array();

            A_ineq_ds_.block(si_index_.con_base_pos_max_start, base_start, si_index_.con_base_pos_max_size, base_dof-1) = -R.leftCols(base_dof-1);
            l_ineq_ds_.segment(si_index_.con_base_pos_max_start,
                               si_index_.con_base_pos_max_size) = (R_dot_vel + (alpha+alpha)*base_pos_dot).array() - alpha*alpha*(base_pos_max - base_pos).array();

            // Mobile base velocity limit
            const VectorXd base_vel = eta_.tail(base_dof);
            const VectorXd base_vel_max = eta_max_.tail(base_dof);

            A_ineq_ds_.block(si_index_.con_base_vel_min_start,
                             base_start,
                             si_index_.con_base_vel_min_size,
                             base_dof) = MatrixXd::Identity(si_index_.con_base_vel_min_size, base_dof);
            l_ineq_ds_.segment(si_index_.con_base_vel_min_start,
                               si_index_.con_base_vel_min_size) = -alpha*(base_vel + base_vel_max);

            A_ineq_ds_.block(si_index_.con_base_vel_max_start,
                             base_start,
                             si_index_.con_base_vel_max_size,
                             base_dof) = -MatrixXd::Identity(si_index_.con_base_vel_max_size, base_dof);
            l_ineq_ds_.segment(si_index_.con_base_vel_max_start,
                               si_index_.con_base_vel_max_size) = -alpha*(base_vel_max - base_vel);
        }
    
        void QPID::setEqConstraint()    
        {
            A_eq_ds_.setZero(neqc_, nx_);
            b_eq_ds_.setZero(neqc_);

            // for dynamics
            A_eq_ds_.block(si_index_.con_dyn_start,si_index_.eta_dot_start,si_index_.con_dyn_size,si_index_.eta_dot_size) = M_tilda_;
            A_eq_ds_.block(si_index_.con_dyn_start,si_index_.torque_start,si_index_.con_dyn_size,si_index_.torque_size) = -MatrixXd::Identity(si_index_.con_dyn_size,si_index_.torque_size);
    
            b_eq_ds_.segment(si_index_.con_dyn_start, si_index_.con_dyn_size) = -g_tilda_;
        }
    } // namespace MobileManipulator
} // namespace drc
